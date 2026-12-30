#!/usr/bin/env python3
"""Uçuş videosuna evre ve ölçüm yazıları ekler, sakin seyri hızlandırır.  (ffmpeg, numpy)

    python3 tools/video_kurgu.py [kayit/son] [cikti.mp4]
Klasörde dipper.mp4, ucus.csv ve gorev.log bulunmalı (./scripts/calistir.sh --video üretir).
"""
import os
import re
import subprocess
import sys
import tempfile
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "kayit", "son")
out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(d, "dipper_kurgu.mp4")
src = os.path.join(d, "dipper.mp4")
with open(os.path.join(d, "ucus.csv")) as f:
    c = {k: i for i, k in enumerate(f.readline().strip().split(","))}
a = np.genfromtxt(os.path.join(d, "ucus.csv"), delimiter=",", skip_header=1, invalid_raise=False)
t = a[:, 0]
dur = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", src]))
try:  # kaydın başladığı simülasyon zamanı
    with open(os.path.join(d, "video_baslangic.txt")) as f:
        t0 = float(f.read())
except (OSError, ValueError):
    t0 = 0.0
son = min(t[-1], t0 + dur)
with open(os.path.join(d, "gorev.log")) as f:
    ev = [(float(x), m) for x, m in re.findall(r"\[ *([\d.]+)s\] DIP: (.*)", f.read())]
AD = [("once dal", "Batıyor, çıkış için hızlanıyor"), ("cikis kosusu", "Çıkış koşusu"), ("tirman", "Su altında burnunu kaldırıyor"),
      ("sudan cikti", "Sudan çıktı, kanatlar açılıyor"), ("ucusta", "ArduPlane ile uçuş"), ("motor dur", "Dalış: kanatlar katlanıyor"),
      ("suya giris", "Suya giriş"), ("yuzme", "Su altında yüzüyor"), ("gorev sonu", "Yüzeye çıkıyor"), ("yuzeyde", "Yüzeyde, görev bitti"),
      ("suya dustu", "Suya düştü, yeniden deniyor")]
phase = [(t0, "Suda yüzerek bekliyor")] + [(x, n) for x, m in ev for k, n in AD if k in m]

# Parçalar: geçişler gerçek hızda, bekleme ve sakin uçuş hızlı
seg, fast = [], 6
if len(phase) < 2:
    sys.exit("Görev başlamamış, kurgulanacak bir şey yok")
start = phase[1][0] - 2
seg.append((max(t0, start - 4), start, 1))
cur = start
for i, (x, n) in enumerate(phase):
    if n == "ArduPlane ile uçuş":
        nxt = next((y for y, m in phase[i + 1:] if m.startswith("Dalış")), son)
        seg += [(cur, x + 4, 1), (x + 4, nxt - 3, fast)]
        cur = nxt - 3
seg.append((cur, son, 1))
seg = [(p - t0, min(q - t0, dur), k) for p, q, k in seg if q - p > 0.1]


def ts(x):
    x = max(0, x)
    return f"{int(x // 3600)}:{int(x // 60) % 60:02d}:{x % 60:05.2f}"


L = ["[Script Info]", "PlayResX: 1280", "PlayResY: 720", "[V4+ Styles]",
     "Format: Name,Fontname,Fontsize,PrimaryColour,OutlineColour,BackColour,Bold,BorderStyle,Outline,Shadow,Alignment,MarginL,MarginR,MarginV",
     "Style: evre,DejaVu Sans,34,&H00FFFFFF,&H00402A10,&H00000000,1,1,2.5,0,7,36,36,30",
     "Style: olcu,DejaVu Sans Mono,24,&H00FFFFFF,&H00402A10,&H00000000,0,1,2,0,1,36,36,28",
     "Style: hiz,DejaVu Sans,28,&H0066D9FF,&H00402A10,&H00000000,1,1,2.5,0,9,36,36,30",
     "[Events]", "Format: Start,End,Style,Text"]
for i, (x, n) in enumerate(phase):
    e = phase[i + 1][0] if i + 1 < len(phase) else son
    L.append(f"Dialogue: {ts(x - t0)},{ts(e - t0)},evre,{n}")
for x in np.arange(max(t0, t[0]), son, 0.2):
    r = a[min(np.searchsorted(t, x), len(t) - 1)]
    z = r[c["z"]]
    yer = f"derinlik {max(0, -z):4.1f} m" if r[c["submerged"]] > 0.5 else f"irtifa  {z:5.1f} m"
    L.append(f"Dialogue: {ts(x - t0)},{ts(x - t0 + 0.2)},olcu,{yer}   hız {r[c['v']]:4.1f} m/s   burun {r[c['pitch']]:+4.0f}°   "
             f"kanat %{100 * (1 - r[c['sweep_deg']] / 88):3.0f} açık")
for p, q, k in seg:
    if k > 1:
        L.append(f"Dialogue: {ts(p)},{ts(q)},hiz,{k}x hızlı")
with tempfile.TemporaryDirectory() as tmp:
    ass = os.path.join(tmp, "y.ass")
    with open(ass, "w") as f:
        f.write("\n".join(L) + "\n")
    n = len(seg)
    fc = f"[0:v]ass={ass},split={n}" + "".join(f"[i{k}]" for k in range(n)) + ";"
    fc += "".join(f"[i{k}]trim={p:.2f}:{q:.2f},setpts=(PTS-STARTPTS)/{s}[o{k}];" for k, (p, q, s) in enumerate(seg))
    fc += "".join(f"[o{k}]" for k in range(n)) + f"concat=n={n}:v=1,fps=30[v]"
    subprocess.check_call(["ffmpeg", "-v", "error", "-y", "-i", src, "-filter_complex", fc, "-map", "[v]", "-c:v", "libx264",
                           "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out])
print(out)
