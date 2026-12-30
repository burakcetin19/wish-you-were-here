"""Görev node'u: /dipper/gorev

Rotayı otopilota yükler, aracı arm eder, uçuş bacaklarını ArduPlane AUTO'ya, su geçişlerini /dipper/gecis action'ına verir:
  sudan kalk -> tur -> dal-yüz-çık -> tur -> dal ve yüzeyde bitir
"""
import math
import os
import sys
import threading
import time

import rclpy
from dipper_msgs.action import Gecis
from mavros_msgs.msg import State, Waypoint, WaypointReached
from mavros_msgs.srv import CommandBool, SetMode, WaypointPush, WaypointSetCurrent
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64, String

WP, HIZ, BEKLE = 16, 178, 17  # MAV_CMD_NAV_WAYPOINT, DO_CHANGE_SPEED, NAV_LOITER_UNLIM


def rota(enlem, boylam, tam=True):
    """(madde listesi, bacaklar). Bacak: (ilk madde, geçişin başlayacağı madde). Ofsetler m, başlangıca göre doğu/kuzey.

    Her bacağın sonunda bir bekleme turu var: geçiş başlamazsa araç dalmaz, havada döner.
    """
    liste, bacaklar = [], []

    def ekle(komut, d=0.0, k=0.0, irtifa=0.0, p=(0.0, 0.0, 0.0, 0.0)):
        konumlu = komut != HIZ
        liste.append(Waypoint(
            frame=Waypoint.FRAME_GLOBAL_REL_ALT, command=komut, is_current=not liste, autocontinue=True,
            param1=float(p[0]), param2=float(p[1]), param3=float(p[2]), param4=float(p[3]),
            x_lat=enlem + k / 111319.5 if konumlu else 0.0,
            y_long=boylam + d / (111319.5 * math.cos(math.radians(enlem))) if konumlu else 0.0, z_alt=float(irtifa)))
        return len(liste) - 1

    def dalisa_yaklas():  # yavaş ve alçak yaklaş: çarpma yükü hızla artar
        ekle(WP, -20, -190, 7)
        ekle(HIZ, p=(0, 15.5, -1, 0))
        son = ekle(WP, 0, -60, 6)
        ekle(BEKLE, 0, 60, 25)
        return son

    ekle(WP)  # ev
    ilk = ekle(WP, 0, 230, 30)
    ekle(WP, -170, 260, 35)
    son = ekle(WP, -190, -160, 30)
    if not tam:
        ekle(BEKLE, -100, 50, 30)
        return liste, [(ilk, son)]
    bacaklar.append((ilk, dalisa_yaklas()))
    ilk = ekle(HIZ, p=(0, 18, -1, 0))
    ekle(WP, 0, 300, 30)
    ekle(WP, -170, 320, 30)
    ekle(WP, -190, -160, 25)
    bacaklar.append((ilk, dalisa_yaklas()))
    return liste, bacaklar


class Hata(Exception):
    pass


class Gorev(Node):
    def __init__(self):
        super().__init__('gorev')
        p = {k: self.declare_parameter(k, v).value for k, v in
             {'gorev': 'tam', 'derinlik': 3.0, 'yuzme': 25.0, 'ruzgar': 0.0, 'kayit': ''}.items()}
        self.a = p
        self.gunluk = None
        self.durum, self.konum, self.z = State(), None, 0.0
        self.ulasilan, self.uyari, self.z_en = set(), 0, [0.0, 0.0]
        cg = ReentrantCallbackGroup()
        s = {'qos_profile': qos_profile_sensor_data, 'callback_group': cg}
        self.create_subscription(State, '/mavros/state', lambda m: setattr(self, 'durum', m), **s)
        self.create_subscription(NavSatFix, '/mavros/global_position/global', self.konum_al, **s)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt', self.irtifa_al, **s)
        self.create_subscription(WaypointReached, '/mavros/mission/reached',
                                 lambda m: self.ulasilan.add(m.wp_seq), 10, callback_group=cg)
        self.create_subscription(String, 'olay', self.olay, 50, callback_group=cg)
        self.p_durum = self.create_publisher(String, 'gorev_durumu', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.c = {k: self.create_client(t, '/mavros/' + ad, callback_group=cg) for k, (t, ad) in {
            'mod': (SetMode, 'set_mode'), 'arm': (CommandBool, 'cmd/arming'),
            'yukle': (WaypointPush, 'mission/push'), 'sira': (WaypointSetCurrent, 'mission/set_current')}.items()}
        self.gecis = ActionClient(self, Gecis, 'gecis', callback_group=cg)

    def konum_al(self, m):
        if m.status.status >= 0 and m.latitude:
            self.konum = (m.latitude, m.longitude)

    def irtifa_al(self, m):
        self.z = m.data
        if self.durum.armed:
            self.z_en = [min(self.z_en[0], m.data), max(self.z_en[1], m.data)]

    def simdi(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def yaz(self, metin):
        self.get_logger().info(metin)
        self.p_durum.publish(String(data=metin))
        if self.gunluk:
            self.gunluk.write(f'[{self.simdi():7.1f}s] {metin}\n')

    def olay(self, m):
        self.uyari += m.data.startswith('UYARI')
        if self.gunluk:  # video_kurgu.py evre yazılarını bu satırlardan alır
            self.gunluk.write(f'[{self.simdi():7.1f}s] DIP: {m.data}\n')

    # --- beklemeler. Süreler gerçek saattir; simülasyon yavaş olabileceği için geniştir
    def bekle(self, kosul, sure, ne):
        son = time.time() + sure
        while not kosul():
            if not rclpy.ok() or time.time() > son:
                raise Hata(ne)
            time.sleep(0.05)

    def iste(self, ad, istek, basari, deneme=60):
        self.bekle(self.c[ad].service_is_ready, 120, f'MAVROS servisi yok: {ad}')
        for _ in range(deneme):
            olay = threading.Event()
            f = self.c[ad].call_async(istek)
            f.add_done_callback(lambda _: olay.set())
            if olay.wait(30) and f.result() and basari(f.result()):
                return f.result()
            if not rclpy.ok():
                break
            time.sleep(1)
        raise Hata(f'otopilot kabul etmedi: {ad}')

    def mod(self, ad):
        for _ in range(20):
            self.iste('mod', SetMode.Request(custom_mode=ad), lambda y: y.mode_sent)
            try:
                return self.bekle(lambda: self.durum.mode == ad, 5, '')
            except Hata:
                pass
        raise Hata(f'{ad} moduna geçilemedi')

    def gecis_yap(self, **istek):
        """Geçişi başlatır, bitene dek bekler."""
        bitti, tutanak = threading.Event(), []

        def sonuc(f):
            tutanak.append(f.result().result)
            bitti.set()

        for _ in range(60):
            olay, kabul = threading.Event(), []
            f = self.gecis.send_goal_async(Gecis.Goal(**istek))
            f.add_done_callback(lambda f: (kabul.append(f.result()), olay.set()))
            if olay.wait(5) and kabul[0].accepted:
                kabul[0].get_result_async().add_done_callback(sonuc)
                break
            time.sleep(1)
        else:
            raise Hata('geçiş node\'u isteği kabul etmedi')
        self.bekle(bitti.is_set, 3600, 'geçiş bitmedi')
        if not tutanak[0].basarili:
            raise Hata(f'geçiş başarısız: {tutanak[0].aciklama}')

    def uc(self, bacak):
        ilk, son = bacak
        self.ulasilan.discard(son)
        self.iste('sira', WaypointSetCurrent.Request(wp_seq=ilk), lambda y: y.success)
        self.mod('AUTO')
        self.yaz(f'AUTO: madde {ilk} -> {son}')
        self.bekle(lambda: son in self.ulasilan, 3600, f'maddeye ulaşılamadı: {son}')

    def yurut(self):
        self.yaz('otopilot bekleniyor')
        self.bekle(lambda: self.durum.connected and self.konum, 600, 'otopilot ya da GPS yok')
        if self.a['kayit']:  # kayıt klasörünü simülasyon açar; ancak bağlantıdan sonra kesin vardır
            self.gunluk = open(os.path.join(self.a['kayit'], 'gorev.log'), 'w', buffering=1)
        self.bekle(lambda: self.gecis.server_is_ready(), 60, 'geçiş node\'u çalışmıyor')
        liste, bacaklar = rota(*self.konum, self.a['gorev'] == 'tam')
        self.iste('yukle', WaypointPush.Request(start_index=0, waypoints=liste), lambda y: y.success)
        self.yaz(f'rota yüklendi, {len(liste)} madde')
        self.mod('MANUAL')
        self.iste('arm', CommandBool.Request(value=True), lambda y: y.success, 300)
        self.yaz('arm edildi')
        G = Gecis.Goal
        self.gecis_yap(tip=G.SUDAN_KALK, irtifa=12.0, ruzgar_yonu=self.a['ruzgar'])
        self.uc(bacaklar[0])
        if self.a['gorev'] == 'tam':
            self.gecis_yap(tip=G.DAL_YUZ_CIK, derinlik=self.a['derinlik'], yuzme_suresi=self.a['yuzme'])
            self.uc(bacaklar[1])
            self.gecis_yap(tip=G.DAL_VE_BITIR)
            self.iste('arm', CommandBool.Request(value=False), lambda y: y.success)


def main():
    rclpy.init()
    n = Gorev()
    y = MultiThreadedExecutor(4)
    y.add_node(n)
    threading.Thread(target=lambda: _dondur(y), daemon=True).start()
    kod = 1
    try:
        n.yurut()
        n.yaz(f'En derin {n.z_en[0]:.1f} m, en yüksek {n.z_en[1]:.1f} m')
        n.yaz('GÖREV TAMAM' + (f', {n.uyari} uyarı' if n.uyari else ''))
        kod = 0
    except Hata as h:
        n.yaz(f'GÖREV TAMAMLANMADI: {h}')
    except KeyboardInterrupt:
        pass
    time.sleep(0.5)
    rclpy.try_shutdown()
    sys.exit(kod)


def _dondur(y):
    try:
        y.spin()
    except ExternalShutdownException:
        pass
