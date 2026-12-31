#!/usr/bin/env python3
"""Görevi yükler, aracı arm eder, AUTO'yu başlatır ve olan biteni yazar.

    python3 scripts/gorev.py                       # tam gösteri görevi
    python3 scripts/gorev.py --gorev kalkis        # yalnız sudan kalkış ve tur
    python3 scripts/gorev.py --derinlik 3 --yuzme 20
Bağlantı: --baglan tcp:127.0.0.1:5760 (varsayılan) veya udp:127.0.0.1:14550
"""
import argparse
import math
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
NAV_SCRIPT_TIME = 42702
REL = M.MAV_FRAME_GLOBAL_RELATIVE_ALT


def wp(seq, cmd, p=(0, 0, 0, 0), lat=0.0, lon=0.0, alt=0.0):
    return M.MAVLink_mission_item_int_message(0, 0, seq, REL, cmd, 0, 1, *map(float, p),
                                              int(lat * 1e7), int(lon * 1e7), float(alt), 0)


def build(home, kind, depth, swim, wind_from=0):
    """Doğu/kuzey ofsetleriyle (m) görev. Araç kuzeye bakarak yüzerken başlar."""
    lat0, lon0 = home
    k = 111319.5

    def at(e, n):
        return lat0 + n / k, lon0 + e / (k * math.cos(math.radians(lat0)))

    items = [wp(0, M.MAV_CMD_NAV_WAYPOINT, lat=lat0, lon=lon0)]

    def add(cmd, p=(0, 0, 0, 0), e=0, n=0, alt=0, pos=True):
        la, lo = at(e, n) if pos else (0, 0)
        items.append(wp(len(items), cmd, p, la, lo, alt))

    W = M.MAV_CMD_NAV_WAYPOINT
    add(NAV_SCRIPT_TIME, (1, 0, 12, wind_from), pos=False)    # sudan kalk
    add(W, e=0, n=230, alt=30)
    add(W, e=-170, n=260, alt=35)
    add(W, e=-190, n=-160, alt=30)
    if kind == "tam":
        add(W, e=-20, n=-190, alt=7)
        add(M.MAV_CMD_DO_CHANGE_SPEED, (0, 15.5, -1, 0), pos=False)  # yavaş ve alçak yaklaş: çarpma yükü hızla artar
        add(W, e=0, n=-60, alt=6)                             # alçal, kuzeye hizalan
        add(NAV_SCRIPT_TIME, (2, 0, depth, swim), pos=False)  # dal, yüz, çık
        add(M.MAV_CMD_DO_CHANGE_SPEED, (0, 18, -1, 0), pos=False)
        add(W, e=0, n=300, alt=30)
        add(W, e=-170, n=320, alt=30)
        add(W, e=-190, n=-160, alt=25)
        add(W, e=-20, n=-190, alt=7)
        add(M.MAV_CMD_DO_CHANGE_SPEED, (0, 15.5, -1, 0), pos=False)
        add(W, e=0, n=-60, alt=6)
        add(NAV_SCRIPT_TIME, (3, 0, 0, 0), pos=False)         # dal, yüzeye çık, bitir
    else:
        add(M.MAV_CMD_NAV_LOITER_UNLIM, e=-100, n=50, alt=30)
    return items


class Arac:
    def __init__(self, url):
        for _ in range(60):
            try:
                self.m = mavutil.mavlink_connection(url, source_system=250, autoreconnect=False)
                break
            except OSError:
                time.sleep(0.5)
        else:
            sys.exit(f"SITL'e bağlanılamadı: {url}")
        if not self.m.wait_heartbeat(timeout=60):
            sys.exit("Heartbeat yok. Gazebo açık ve OYNATILIYOR (play) mu?")
        self.m.mav.request_data_stream_send(self.m.target_system, 1, M.MAV_DATA_STREAM_ALL, 10, 1)
        self.texts = []
        self.t = 0.0  # simülasyon zamanı
        self.ilerleme = time.time()  # simülasyon zamanının en son ilerlediği an

    def pump(self, types=None, timeout=1.0):
        """Bir mesaj okur; STATUSTEXT'leri yazar."""
        x = self.m.recv_match(blocking=True, timeout=timeout)
        if x is None:
            return None
        if (x.get_srcSystem(), x.get_srcComponent()) != (self.m.target_system, 1):
            return False  # ArduPilot, MAVROS gibi başka bağlantıların mesajlarını da iletir; onların saati farklıdır
        n = x.get_type()
        if n == "STATUSTEXT":
            print(f"[{self.t:7.1f}s] {x.text}", flush=True)
            self.texts.append(x.text)
        elif hasattr(x, "time_boot_ms"):
            t = x.time_boot_ms / 1000
            if t > self.t:
                self.t, self.ilerleme = t, time.time()
        return x if (types is None or n in types) else False

    def takildi(self):
        return time.time() - self.ilerleme > 60

    def wait(self, types, timeout):
        end = time.time() + timeout
        while time.time() < end:
            x = self.pump(types)
            if x:
                return x
        return None

    def upload(self, items):
        self.m.mav.mission_count_send(self.m.target_system, 1, len(items), 0)
        end = time.time() + 30
        while time.time() < end:
            x = self.wait(("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"), 5)
            if x is None:
                self.m.mav.mission_count_send(self.m.target_system, 1, len(items), 0)
            elif x.get_type() == "MISSION_ACK":
                if x.type != 0:
                    sys.exit(f"Görev reddedildi: {x.type}")
                return
            else:
                it = items[x.seq]
                it.target_system, it.target_component = self.m.target_system, 1
                self.m.mav.send(it)
        sys.exit("Görev yüklenemedi")

    def set_param(self, name, value):
        for _ in range(5):
            self.m.mav.param_set_send(self.m.target_system, 1, name.encode(), float(value), M.MAV_PARAM_TYPE_REAL32)
            end = time.time() + 2
            while time.time() < end:
                x = self.wait(("PARAM_VALUE",), 1)
                if x and x.param_id == name and abs(x.param_value - float(value)) < 1e-4 * max(1, abs(float(value))):
                    return
        sys.exit(f"Parametre ayarlanamadı: {name}")

    def command(self, cmd, *p, timeout=5):
        p = list(p) + [0] * (7 - len(p))
        self.m.mav.command_long_send(self.m.target_system, 1, cmd, 0, *p)
        end = time.time() + timeout
        while time.time() < end:
            x = self.wait(("COMMAND_ACK",), 1)
            if x and x.command == cmd:
                return x.result
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--baglan", default="tcp:127.0.0.1:5760")
    ap.add_argument("--gorev", choices=["tam", "kalkis"], default="tam")
    ap.add_argument("--derinlik", type=float, default=3.0)
    ap.add_argument("--yuzme", type=float, default=25, help="su altında geçecek süre, s")
    ap.add_argument("--gps-kes", action="store_true", help="su altında GPS'i kes (gerçekçi)")
    ap.add_argument("--param", action="append", default=[], metavar="AD=DEGER", help="ör. --param DIP_CIKIS_ACI=85")
    ap.add_argument("--ruzgar", type=float, default=0, metavar="DERECE",
                    help="rüzgârın geldiği yön (360 = kuzey); ilk kalkış ona karşı yapılır, 0 = bilinmiyor")
    ap.add_argument("--sure", type=float, default=600, help="en çok görev süresi, s (simülasyon zamanı)")
    a = ap.parse_args()

    v = Arac(a.baglan)
    print("Bağlandı. EKF ve GPS bekleniyor...", flush=True)
    pos = None
    bas = time.time()
    # Yavaş bilgisayarda gerçek saat, hızlı modda simülasyon saati erken dolar: ikisi de dolmadan bırakma
    while (v.t < 120 or time.time() - bas < 120) and not v.takildi():
        x = v.pump(("GLOBAL_POSITION_INT", "EKF_STATUS_REPORT"))
        if not x:
            continue
        if x.get_type() == "GLOBAL_POSITION_INT" and x.lat != 0:
            pos = (x.lat / 1e7, x.lon / 1e7)
        elif x.get_type() == "EKF_STATUS_REPORT" and pos and (x.flags & 0x210) == 0x210:
            break
    else:
        sys.exit("EKF hazır olmadı")

    for p in [f"DIP_GPS_KES={int(a.gps_kes)}"] + a.param:
        v.set_param(*p.split("=", 1))
    v.upload(build(pos, a.gorev, a.derinlik, a.yuzme, a.ruzgar))
    print("Görev yüklendi", flush=True)
    for _ in range(60):
        if v.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1) == 0:
            break
        time.sleep(1)
    else:
        sys.exit("Arm edilemedi; yukarıdaki PreArm mesajına bakın")
    v.command(M.MAV_CMD_DO_SET_MODE, 1, 10)  # AUTO
    print("AUTO", flush=True)

    # Süre simülasyon zamanıdır: yavaş bilgisayarda görev yarıda kesilmez. Zaman 60 s ilerlemezse bırak.
    bas = v.t
    last, armed_seen, z_min, z_max = 0, False, 0, 0
    while v.t - bas < a.sure:
        if v.takildi():
            print("Simülasyon 60 saniyedir ilerlemiyor")
            break
        x = v.pump(("VFR_HUD", "GLOBAL_POSITION_INT", "MISSION_CURRENT", "HEARTBEAT"))
        if x is None and time.time() - v.ilerleme > 10:
            print("Bağlantı koptu")
            return 1
        if not x:
            continue
        n = x.get_type()
        if n == "GLOBAL_POSITION_INT":
            alt = x.relative_alt / 1000
            z_min, z_max = min(z_min, alt), max(z_max, alt)
        elif n == "VFR_HUD" and v.t - last >= 5:
            last = v.t
            print(f"[{v.t:7.1f}s] irtifa {x.alt:6.1f} m  hava hızı {x.airspeed:5.1f} m/s  gaz %{x.throttle}", flush=True)
        elif n == "HEARTBEAT" and x.get_srcSystem() == v.m.target_system and x.type == M.MAV_TYPE_FIXED_WING:
            armed = bool(x.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            armed_seen |= armed
            if armed_seen and not armed:
                bas = time.time()
                while time.time() - bas < 2:  # son mesaj, motor kilidinden sonra gelebilir
                    v.pump(())
                break
        if a.gorev == "kalkis" and any("Reached waypoint #4" in t for t in v.texts):
            break
    print(f"En derin {z_min:.1f} m, en yüksek {z_max:.1f} m")
    bad = [t for t in v.texts if "UYARI" in t or "HATA" in t]
    bitti = "yuzeyde" if a.gorev == "tam" else "Reached waypoint #4"
    ok = armed_seen and any(bitti in t for t in v.texts) and not any("HATA" in t or "basarisiz" in t for t in v.texts)
    print(("GÖREV TAMAM" if ok else "GÖREV TAMAMLANMADI") + (f", {len(bad)} uyarı" if bad else ""))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
