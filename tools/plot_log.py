#!/usr/bin/env python3
"""Uçuş kaydını çizer:  python3 tools/plot_log.py [kayit/son/ucus.csv] [cikti.png]   (numpy, matplotlib)"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "kayit", "son", "ucus.csv")
dst = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0] + ".png"
with open(src) as f:
    head = f.readline().strip().split(",")
d = np.genfromtxt(src, delimiter=",", skip_header=1, invalid_raise=False)
c = {k: d[:, i] for i, k in enumerate(head)}
t = c["t"]
wet = c["submerged"] > 0.5

fig, ax = plt.subplots(4, 1, figsize=(12, 10), sharex=True, constrained_layout=True)
panels = [
    (ax[0], "İrtifa / derinlik (m)", [("z", "yükseklik", "#1b6ca8")]),
    (ax[1], "Hız (m/s)", [("v", "toplam hız", "#1b6ca8"), ("airspeed", "hava hızı", "#d9730d")]),
    (ax[2], "Açı (derece)", [("pitch", "yunuslama", "#1b6ca8"), ("sweep_deg", "kanat katlama", "#d9730d")]),
    (ax[3], "İtki (N)", [("thrust_air", "hava pervanesi", "#1b6ca8"), ("thrust_water", "su pervanesi", "#d9730d")]),
]
for a, title, lines in panels:
    a.fill_between(t, 0, 1, where=wet, transform=a.get_xaxis_transform(), color="#9fd3e6", alpha=0.45, lw=0, label="su altında")
    for key, lab, col in lines:
        a.plot(t, c[key], color=col, lw=1.4, label=lab)
    a.set_title(title, loc="left", fontsize=11)
    a.grid(alpha=0.25)
    for s in ("top", "right"):
        a.spines[s].set_visible(False)
    a.legend(loc="lower right", bbox_to_anchor=(1, 1.0), ncols=3, frameon=False, fontsize=9)
ax[3].set_xlabel("Simülasyon zamanı (s)")
fig.savefig(dst, dpi=130)
print(dst)
