"""Hava-su geçişlerini ROS 2'den yöneten node: /dipper/gecis_kontrol

  action  /dipper/gecis                      dipper_msgs/Gecis   sudan kalk | dal-yüz-çık | dal ve bitir
  sub     /mavros/imu/data                   tutum ve dönme hızı; kontrol döngüsünü bu mesaj işletir (50 Hz)
  sub     /mavros/global_position/rel_alt    yükseklik (su altında basınçtan)
  sub     /mavros/vfr_hud, /mavros/wind_estimation, /mavros/state
  pub     /mavros/rc/override                servo komutları (kanal 9-15) ve canlılık sayacı (kanal 16)
  pub     /dipper/evre, /dipper/olay         std_msgs/String

Otopilottaki dipper_su.lua komutları servolara geçirir. Sayaç 0,3 s durursa aracı kendi başına yüzeye çıkarır.
"""
import math
import threading
import time

import rclpy
from dipper_msgs.action import Gecis
from geometry_msgs.msg import TwistWithCovarianceStamped
from mavros_msgs.msg import OverrideRCIn, State, VfrHud
from mavros_msgs.srv import MessageInterval, SetMode
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String

from .gecis import DAL_VE_BITIR, SUDAN_KALK, VARSAYILAN, GecisKontrol, Olcum

HIZLAR = {30: 50.0, 33: 50.0, 74: 25.0, 36: 10.0, 168: 2.0}  # ATTITUDE, GLOBAL_POSITION_INT, VFR_HUD, SERVO_OUTPUT_RAW, WIND


def ned_frd(q):
    """ROS'un ENU/FLU kuaterniyonundan gövde FRD -> dünya NED dönüş matrisi."""
    x, y, z, w = q.x, q.y, q.z, q.w
    r = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
         (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
         (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
    return tuple((s * r[i][0], -s * r[i][1], -s * r[i][2]) for i, s in ((1, 1), (0, 1), (2, -1)))


def ruzgar_yonu(v):
    """MAVROS rüzgârın GİTTİĞİ yönü verir (x doğu, y kuzey); (geldiği yön rad, hız m/s) döndürür."""
    return math.atan2(-v.x, -v.y), math.hypot(v.x, v.y)


class GecisNode(Node):
    def __init__(self):
        super().__init__('gecis_kontrol')
        ayar = {k: self.declare_parameter(k, v).value for k, v in VARSAYILAN.items()}
        son = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_evre = self.create_publisher(String, 'evre', son)
        self.p_olay = self.create_publisher(String, 'olay', 10)
        self.p_kumanda = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)
        self.kontrol = GecisKontrol(ayar, self.olay)
        self.kilit, self.bitti = threading.Lock(), threading.Event()
        self.z = self.hud = self.ruzgar = self.olcum = None
        self.mod, self.etkin, self.sayac, self.evre, self.loiter = '', False, 0, None, False

        g = MutuallyExclusiveCallbackGroup()
        s = {'qos_profile': qos_profile_sensor_data, 'callback_group': g}
        self.create_subscription(Imu, '/mavros/imu/data', self.dongu, **s)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt', lambda m: setattr(self, 'z', m.data), **s)
        self.create_subscription(VfrHud, '/mavros/vfr_hud', lambda m: setattr(self, 'hud', m), **s)
        self.create_subscription(TwistWithCovarianceStamped, '/mavros/wind_estimation', self.ruzgar_al, **s)
        self.create_subscription(State, '/mavros/state', lambda m: setattr(self, 'mod', m.mode), **s)
        cg = ReentrantCallbackGroup()
        self.c_mod = self.create_client(SetMode, '/mavros/set_mode', callback_group=cg)
        self.c_hiz = self.create_client(MessageInterval, '/mavros/set_message_interval', callback_group=cg)
        self.hizlar = dict(HIZLAR)
        threading.Thread(target=self.hizlari_ayarla, daemon=True).start()
        ActionServer(self, Gecis, 'gecis', self.yurut, callback_group=cg,
                     goal_callback=self.kabul, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.evre_yay()

    # --- ölçümler
    def ruzgar_al(self, m):
        self.ruzgar = ruzgar_yonu(m.twist.twist.linear)

    def hizlari_ayarla(self):
        """Kontrolün istediği mesaj hızlarını otopilottan ister; kabul edilene dek dener."""
        while rclpy.ok() and self.hizlar:
            time.sleep(1.0)
            if self.c_hiz.service_is_ready() and self.mod:
                for no, hz in list(self.hizlar.items()):
                    y = self.cagir(self.c_hiz, MessageInterval.Request(message_id=no, message_rate=hz))
                    if y and y.success:
                        self.hizlar.pop(no)

    @staticmethod
    def cagir(istemci, istek, sure=5.0):
        olay = threading.Event()
        f = istemci.call_async(istek)
        f.add_done_callback(lambda _: olay.set())
        return f.result() if olay.wait(sure) else None

    # --- kontrol döngüsü
    def dongu(self, m):
        if self.z is None or self.hud is None:
            return
        g = m.angular_velocity
        h = self.hud
        o = Olcum(self.get_clock().now().nanoseconds * 1e-9, self.z, ned_frd(m.orientation), (g.x, -g.y, -g.z),
                  h.airspeed, h.groundspeed, h.climb, self.ruzgar)
        with self.kilit:
            self.olcum = o
            if not self.etkin:
                return
            k = self.kontrol.adim(o)
            if self.kontrol.sonuc:
                self.bitti.set()
                bekleme = o.t - self.kontrol.evre_t
                if o.z > 1 and bekleme > 6 and self.mod == 'MANUAL' and not self.loiter:
                    self.loiter = True  # kimse devralmadı: araç havada başıboş kalmasın
                    self.c_mod.call_async(SetMode.Request(custom_mode='LOITER'))
                if (o.z > 1 and self.mod != 'MANUAL') or (o.z <= 1 and bekleme > 3):
                    self.birak()
                    return
            self.sayac = (self.sayac + 1) % 8
            self.kumanda_yay(k.pwm(), 1200 + 100 * self.sayac)
        self.evre_yay()

    def kumanda_yay(self, servolar, sayac):
        bos = OverrideRCIn.CHAN_NOCHANGE
        self.p_kumanda.publish(OverrideRCIn(channels=[bos] * 8 + servolar + [sayac, bos, bos]))

    def birak(self):
        """Servoları otopilota geri ver (sayaç 1000 = temiz bırakma)."""
        self.etkin = False
        self.kontrol.evre = 'UCUS' if self.olcum.z > 1 else 'BITTI'
        for _ in range(3):
            self.kumanda_yay([1500, 1500, 1000, 1500, 1500, 1000, 1000], 1000)

    def olay(self, metin):
        self.p_olay.publish(String(data=metin))
        (self.get_logger().warning if metin.startswith('UYARI') else self.get_logger().info)(metin)

    def evre_yay(self):
        e = 'UCUS' if self.kontrol.evre == 'TUT' and self.kontrol.sonuc[1] != 'yuzeyde' else self.kontrol.evre
        e = 'BITTI' if e == 'TUT' else e
        if e != self.evre:
            self.evre = e
            self.p_evre.publish(String(data=e))

    # --- action
    def kabul(self, istek):
        if self.hizlar or self.olcum is None or (self.etkin and not self.kontrol.sonuc) or not 1 <= istek.tip <= 3:
            self.get_logger().warning('geçiş reddedildi: veri yok, başka geçiş sürüyor ya da tip geçersiz')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def yurut(self, g):
        i = g.request
        with self.kilit:
            self.bitti.clear()
            self.kontrol.basla(i.tip, self.olcum, i.derinlik, i.yuzme_suresi, i.irtifa, i.ruzgar_yonu)
            self.loiter = False
            self.etkin = True  # komutlar hemen akar; servo geçidi moddan bağımsızdır
        self.evre_yay()
        if i.tip != SUDAN_KALK:  # MANUAL: ArduPlane'in kendi integralleri bu sırada şişmesin
            self.cagir(self.c_mod, SetMode.Request(custom_mode='MANUAL'))
        vazgecti = False
        while rclpy.ok() and not self.bitti.wait(0.2):
            with self.kilit:
                if g.is_cancel_requested and not vazgecti:
                    vazgecti = True
                    self.kontrol.vazgec(self.olcum)
                f = Gecis.Feedback(evre=self.kontrol.evre, derinlik=float(-self.olcum.z),
                                   sure=float(self.olcum.t - self.kontrol.evre_t))
            g.publish_feedback(f)
        basarili, aciklama = self.kontrol.sonuc or (False, 'kapatıldı')
        g.canceled() if vazgecti else g.succeed() if basarili else g.abort()
        self.evre_yay()
        return Gecis.Result(basarili=basarili, aciklama=aciklama)


def main():
    rclpy.init()
    n = GecisNode()
    y = MultiThreadedExecutor(4)
    y.add_node(n)
    try:
        y.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
