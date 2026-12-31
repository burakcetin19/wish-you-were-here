#!/usr/bin/env python3
"""Rastgele rüzgâr, akıntı, dalga ve itkiyle tam görevi tekrar tekrar uçurur (Gazebo'suz, hızlı).
İlk kalkışta rüzgâr yönü göreve +-20 derece hatayla verilir (pilotun gözlemi).
Kanadın su altında (0,5 m'den derinde) hiç açılmadığını da sınar.

    python3 tests/rastgele_gorev.py --adet 12 --tohum 500 --gps-kes
    python3 tests/rastgele_gorev.py --adet 4 --tohum 500 --ros      kontrol ROS 2 node'larında; gerçek zamanlı, görev başına ~5 dakika
"""
import argparse
import math
import os
import random
import re
import shutil
import signal
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def arduplane():
    r = subprocess.run(["bash", "-c", f"source '{ROOT}/scripts/ortak.sh'; arduplane_bul"], capture_output=True, text=True)
    return r.stdout.strip() or sys.exit("Önce ./scripts/kur.sh")


def olc(csv):
    """(motorla su altındayken kanat açık geçen süre s, en derin m, tepe yük g, görev sonunda yüzerken devrildi mi)"""
    acik, derin, g, once, devrik = 0.0, 0.0, 0.0, 0.0, False
    with open(csv) as f:
        c = {k: n for n, k in enumerate(f.readline().strip().split(","))}
        for line in f:
            try:
                x = [float(q) for q in line.split(",")]
                t, z, sw, ag, su = x[0], x[c["z"]], x[c["sweep_deg"]], x[c["acc_g"]], x[c["thrust_water"]]
                yatis = abs(x[c["roll"]])
            except (ValueError, IndexError):  # simülasyon kapatılırken yarım kalan satır
                continue
            if z < -0.5 and sw < 80 and su > 1:
                acik += t - once
            devrik = sw < 80 and (devrik or yatis > 90)  # kanat son kez açıldıktan sonrası
            derin, g, once = min(derin, z), max(g, ag), t
    return acik, derin, g, devrik


def ros_uc(i, d, ruzgar):
    """Görevi ros2 launch ile uçurur, olay günlüğünü döndürür."""
    ortam = dict(os.environ, DIPPER_SIRA=str(1 + i), DIPPER_MODEL=f"{d}/model", DIPPER_KAYIT=d, ROS_DOMAIN_ID=str(40 + i % 60))
    p = subprocess.Popen(["ros2", "launch", "dipper_ros", "dipper.launch.py", "gazebo:=yok", "kapat:=true", f"ruzgar:={ruzgar}"],
                         env=ortam, stdout=open(f"{d}/ros.log", "w"), stderr=subprocess.STDOUT)
    try:
        p.wait(700)
    except subprocess.TimeoutExpired:
        p.send_signal(signal.SIGINT)
        p.wait()
    try:
        with open(f"{d}/gorev.log") as f:
            return f.read()
    except OSError:
        return ""


def run(i, a, ap):
    g = random.Random(a.tohum + i)
    v = dict(wind_n=g.uniform(-5, 5), wind_e=g.uniform(-5, 5), current_n=g.uniform(-.3, .3), current_e=g.uniform(-.3, .3),
             wave_amp=g.uniform(0, .2), wave_len=g.uniform(6, 16),
             air_thrust_max=82 * g.uniform(.92, 1.08), water_thrust_max=60 * g.uniform(.92, 1.08))
    with tempfile.TemporaryDirectory(prefix="dipper_") as d:
        shutil.copytree(f"{ROOT}/models/dipper", f"{d}/model")
        shutil.copytree(f"{ROOT}/ardupilot/scripts", f"{d}/scripts")
        with open(f"{d}/model/tuning.params") as f:
            t = f.read()
        for k, x in v.items():
            t = re.sub(rf"(?m)^{k}\s+\S+", f"{k} {x:.3f}", t)
        with open(f"{d}/model/tuning.params", "w") as f:
            f.write(t)
        ruzgar = (math.degrees(math.atan2(-v['wind_e'], -v['wind_n'])) + g.uniform(-20, 20)) % 359 + 1
        if a.ros:
            out = ros_uc(i, d, ruzgar)
            if a.sakla:
                shutil.copytree(d, f"{a.sakla}/{i}", dirs_exist_ok=True)
            return degerlendir(v, out, olc(f"{d}/ucus.csv"))
        n = 1 + i  # 5760/9002 normal kullanıma kalsın
        null = subprocess.DEVNULL
        sim = subprocess.Popen([f"{ROOT}/build/dipper_headless", "--model", f"{d}/model", "--log", f"{d}/u.csv", "--port", str(9002 + 10 * n)], stdout=null, stderr=null)
        sitl = subprocess.Popen([ap, "--model", "JSON:127.0.0.1", "-I", str(n), "--speedup", "20", "--defaults", f"{ROOT}/ardupilot/dipper.param",
                                 "--home", "36.95,28.10,0,0", "-w"], cwd=d, stdout=null, stderr=null)
        try:
            cmd = [sys.executable, f"{ROOT}/scripts/gorev.py", "--baglan", f"tcp:127.0.0.1:{5760 + 10 * n}", "--sure", "600",
                   "--ruzgar", f"{ruzgar:.0f}"]
            out = subprocess.run(cmd + (["--gps-kes"] if a.gps_kes else []), capture_output=True, text=True, timeout=240).stdout
        except subprocess.TimeoutExpired as e:
            out = (e.stdout or b"").decode(errors="ignore")
        finally:
            for p in (sitl, sim):
                p.kill()
                p.wait()
        olcum = olc(f"{d}/u.csv")
        if a.sakla:
            shutil.copy(f"{d}/u.csv", f"{a.sakla}/{i}.csv")
    return degerlendir(v, out, olcum)


def degerlendir(v, out, olcum):
    dip = re.findall(r"DIP: (.*)", out.split("En derin")[0])
    # Bitti: iki kez sudan havalandı ve yüzeye döndü. Çıkamayıp yüzeyde kalmak bitmek değildir.
    bitti = "yuzeyde" in dip and sum("ucusta" in x for x in dip) >= 2 and not any("basarisiz" in x for x in dip) and "TAMAMLANMADI" not in out
    uyari = [x for x in dip if "UYARI" in x]
    if not bitti:  # nerede kaldığı görülsün
        uyari.append("son satır: " + (out.strip().splitlines() or ["çıktı yok"])[-1])
    return v, bitti, sum("ucusta" in x for x in dip), uyari, olcum


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--adet", type=int, default=12)
    p.add_argument("--tohum", type=int, default=0)
    p.add_argument("--paralel", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    p.add_argument("--gps-kes", action="store_true")
    p.add_argument("--ros", action="store_true", help="kontrol ROS 2'de (GPS su altında hep kesik); önce ros2/install/setup.bash")
    p.add_argument("--sakla", default="", help="uçuş kayıtlarının kopyalanacağı klasör")
    a = p.parse_args()
    if not a.ros:
        import pymavlink  # noqa: F401  gorev.py ister; yoksa bütün görevler sessizce başarısız görünürdü
    ap = arduplane()
    with ThreadPoolExecutor(a.paralel) as ex:
        res = list(ex.map(lambda i: run(i, a, ap), range(a.adet)))
    for i, (v, done, up, warn, (acik, derin, tepe, devrik)) in enumerate(res):
        print(f"{i:3d} {'bitti ' if done else 'BİTMEDİ'} rüzgâr K{v['wind_n']:+.1f} D{v['wind_e']:+.1f} m/s  dalga {v['wave_amp']:.2f} m  en derin {derin:.1f} m  tepe {tepe:.0f} g  su altında kanat açık {acik:.1f} s  {'yüzerken devrildi  ' if devrik else ''}{warn or ''}")
    done = sum(r[1] for r in res)
    print(f"Görev tamamlandı: {done}/{a.adet}   uyarısız: {sum(r[1] and not r[3] for r in res)}/{a.adet}")
    kapali = sum(r[4][0] < 0.3 for r in res)  # dalgalı yüzeyi delerken açılmanın ilk anı sayılmaz
    print(f"Kanat su altında hep kapalı: {kapali}/{a.adet}   görev sonunda yüzerken devrilen: {sum(r[4][3] for r in res)}/{a.adet}")
    sys.exit(0 if done == kapali == a.adet else 1)


if __name__ == "__main__":
    main()
