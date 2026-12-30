#!/usr/bin/env python3
"""ROS 2 kontrol node'u görevin ortasında ölürse araç kendini kurtarıyor mu? (Gazebo'suz, gerçek zamanlı, ~3 dakika)

    source ros2/install/setup.bash && python3 tests/ros_kopma.py

İki görev aynı anda uçar. Birinde node yüzerken, ötekinde araç sudan yeni çıkmışken zorla kapatılır.
Yüzerken beklenen: yüzeye çıkıp orada kalmak. Sudan çıkarken beklenen: uçmayı sürdürmek; olmuyorsa, yani araç suya
düşerse, yine yüzeye çıkıp orada kalmak. Hangisinin olduğu yazılır.
"""
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

DURUM = {'yüzerken': (r'DIP: yuzme', 5.0, 30), 'sudan çıkarken': (r'DIP: sudan cikti', 0.3, 40)}


def oku(yol):
    try:
        with open(yol) as f:
            return f.read()
    except OSError:
        return ''


def ucus(yol):
    with open(yol) as f:
        c = {k: n for n, k in enumerate(f.readline().strip().split(','))}
        for s in f:
            try:
                x = [float(v) for v in s.split(',')]
                yield x[0], x[c['z']], x[c['sweep_deg']]
            except (ValueError, IndexError):
                pass


def dene(i, ad):
    desen, gecikme, izle = DURUM[ad]
    d = tempfile.mkdtemp(prefix='dipper_kopma_')
    ortam = dict(os.environ, DIPPER_SIRA=str(20 + i), DIPPER_KAYIT=d, ROS_DOMAIN_ID=str(80 + i))
    p = subprocess.Popen(['ros2', 'launch', 'dipper_ros', 'dipper.launch.py', 'gazebo:=yok'], env=ortam,
                         stdout=open(f'{d}/ros.log', 'w'), stderr=subprocess.STDOUT)
    try:
        son = time.time() + 240
        while not re.search(desen, oku(f'{d}/gorev.log')):
            if time.time() > son or p.poll() is not None:
                return ad, False, 'görev o evreye gelmedi', d
            time.sleep(0.05)
        time.sleep(gecikme)
        no = int(re.search(r'gecis_kontrol-\d+\]: process started with pid \[(\d+)\]', oku(f'{d}/ros.log')).group(1))
        t_kopma = list(ucus(f'{d}/ucus.csv'))[-1][0]
        os.kill(no, signal.SIGKILL)
        time.sleep(izle)
    finally:
        p.send_signal(signal.SIGINT)
        p.wait()
    iz = [x for x in ucus(f'{d}/ucus.csv') if x[0] > t_kopma]
    z = [x[1] for x in iz if x[0] > iz[-1][0] - 5]
    yedek = 'yedek kontrol' in oku(f'{d}/ros.log')
    if ad == 'yüzerken':
        # Yüzeye varana dek kanat katlı, sonunda yüzeyde
        acik = sum(1 for _, h, k in iz if h < -0.5 and k < 80)
        return ad, yedek and min(z) > -0.5 and max(z) < 0.5 and not acik, f'son 5 s yükseklik {min(z):.2f}..{max(z):.2f} m, su altında kanat {"AÇILDI" if acik else "kapalı"}', d
    alt = min(x[1] for x in iz)
    ne = 'uçuyor' if alt > 0 and min(z) > 8 else 'suya düştü, yüzeyde' if min(z) > -0.5 and max(z) < 0.5 else 'KAYIP'
    return ad, yedek and ne != 'KAYIP', f'{ne}; en alçak {alt:.1f} m, son 5 s yükseklik {min(z):.1f}..{max(z):.1f} m', d


def main():
    with ThreadPoolExecutor(2) as h:
        s = list(h.map(dene, range(2), DURUM))
    for ad, tamam, ne, d in s:
        print(f'{"KURTULDU" if tamam else "KURTULAMADI"}  ROS 2 {ad} koptu: {ne}  ({d})')
    sys.exit(0 if all(x[1] for x in s) else 1)


if __name__ == '__main__':
    main()
