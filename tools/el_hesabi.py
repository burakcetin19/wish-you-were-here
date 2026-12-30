#!/usr/bin/env python3
"""README'deki el hesaplarını araç dosyasından yapar ve uçuş kaydıyla karşılaştırır.

    python3 tools/el_hesabi.py [kayit/son/ucus.csv]     tablo (tam görev kaydı ister)
    python3 tools/el_hesabi.py --sekil                  docs/denge.png ve docs/kaldirma.png dosyalarını yeniler
"""
import math
import os
import sys

import numpy as np

KOK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
G = 9.80665


def oku(ad):
    with open(os.path.join(KOK, "models", "dipper", ad)) as f:
        for satir in f:
            p = satir.split("#")[0].split()
            if p:
                yield p[0], [float(x) for x in p[1:]]


ayar = {k: v[0] for k, v in oku("tuning.params")}
serit, govde = [], []
for k, v in oku("vehicle.params"):
    if k == "strip":
        serit.append(v)
    elif k == "seg":
        govde.append(v)
    elif k == "pivot":
        mil = np.array(v)
    elif k == "sweep_max":
        KATLI = v[0]
    elif k == "base":
        taban = v
    elif k == "wing":
        kanat = v
kanatlar = [s for s in serit if s[0]]
M = taban[0] + 2 * kanat[0]
HACIM = sum(s[12] for s in serit) + sum(s[5] for s in govde)
ALAN = sum(s[10] * s[11] for s in kanatlar)
A0, CLMAX, AR = kanatlar[0][13], kanatlar[0][15], kanatlar[0][16]
EGIM = 2 * math.pi * 0.92 * AR / (AR + 2)


def tasi(p, grup, aci):
    """Kanat ekseninden gövde eksenine. grup 1 sağ, 2 sol."""
    a, y = (-aci, -1) if grup == 1 else (aci, 1)
    c, s = math.cos(a), math.sin(a)
    return np.array([mil[0], y * mil[1], mil[2]]) + np.array([c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]])


def merkezler(aci):
    """(ağırlık merkezi, kaldırma merkezi)"""
    am = taban[0] * np.array(taban[1:4])
    km = sum(s[5] * np.array(s[:3]) for s in govde)
    for g in (1, 2):
        am = am + kanat[0] * tasi(np.array(kanat[1:4]) * [1, 1 if g == 1 else -1, 1], g, aci)
    for s in serit:
        p = np.array(s[1:4])
        km = km + s[12] * (tasi(p, int(s[0]), aci) if s[0] else p)
    return am / M, km / HACIM


def katsayilar(a):
    """src/dipper_core.hpp içindeki kaldırma ve sürükleme modeli (kanat, kumanda sıfır)."""
    ae = a - A0
    sig = 1 / (1 + np.exp(-np.clip((abs(ae) - CLMAX / EGIM * 1.15) / 0.035, -40, 40)))
    cl_bagli = np.clip(EGIM * ae, -1.3 * CLMAX, 1.3 * CLMAX)
    cl = (1 - sig) * cl_bagli + sig * 1.05 * np.sin(2 * a)
    cd = (1 - sig) * (ayar["cd0_surf"] + cl_bagli ** 2 / (math.pi * 0.8 * AR)) + sig * (ayar["cd0_surf"] + 1.9 * np.sin(a) ** 2)
    return cl, cd


def tablo(yol):
    with open(yol) as f:
        ad = f.readline().strip().split(",")
    d = np.genfromtxt(yol, delimiter=",", skip_header=1, invalid_raise=False)
    c = {k: d[:, i] for i, k in enumerate(ad)}
    if not (c["z"] > 20).any() or not ((c["submerged"] == 1) & (c["thrust_water"] > 5)).any():
        sys.exit(f"{yol}: uçuş ve yüzme içeren tam bir görev kaydı gerekli")
    t, tr = c["t"], lambda k: np.gradient(c[k], c["t"])
    rho, rhow = ayar["rho_air"], ayar["rho_water"]
    satir = [("Büyüklük", "El hesabı", "Kayıt")]
    s = (t > 3) & (t < 20) & (c["thrust_water"] < 0.1)
    satir.append(("Yüzerken batık oran", f"%{100 * M / (rhow * HACIM):.1f}", f"%{100 * c['submerged'][s].mean():.1f}"))
    s = (c["submerged"] == 0) & (c["z"] > 20) & (abs(c["roll"]) < 4) & (abs(tr("pitch")) < 1.5) & (abs(tr("z")) < 0.3)
    V = c["airspeed"][s].mean()
    a = math.degrees(2 * M * G / (rho * ALAN * V * V) / EGIM + A0)
    satir.append((f"Düz uçuşta hücum açısı ({V:.1f} m/s)", f"{a:.2f}°", f"{c['alpha'][s].mean():.2f}°"))
    s = (c["submerged"] == 1) & (c["thrust_water"] > 5) & (abs(tr("v")) < 0.05) & (abs(tr("pitch")) < 2) & (c["pitch"] < 15)
    V, T = c["v"][s].mean(), c["thrust_water"][s]
    tam = ayar["water_thrust_max"] * (1 - V / ayar["water_v_zero"])
    satir.append((f"Su motorunun tam gaz itkisi ({V:.2f} m/s)", f"{tam:.1f} N", f"{np.percentile(T, 95):.1f} N"))
    for x in satir:
        print(f"{x[0]:44s} {x[1]:>12s} {x[2]:>12s}")


def ozet():
    (a0, k0), (a1, k1) = merkezler(0), merkezler(KATLI)
    F = ayar["rho_water"] * G * HACIM
    print(f"kütle {M:.3f} kg, taşırılan hacim {1000 * HACIM:.2f} L, kaldırma {F:.1f} N, ağırlık {M * G:.1f} N, fark {F - M * G:.2f} N")
    for ad, a, k in (("açık", a0, k0), ("katlı", a1, k1)):
        print(f"kanat {ad}: ağırlık merkezi x={a[0] * 100:.1f} cm, kaldırma merkezi x={k[0] * 100:.1f} cm, "
              f"ara {(a[0] - k[0]) * 100:.1f} cm, yatayken burun aşağı moment {F * (a[0] - k[0]):.1f} N·m")
    tepe = katsayilar(np.radians(np.linspace(0, 16, 300)))[0].max()  # yumuşak kopma yüzünden CLMAX'tan düşüktür
    print(f"kanat alanı {ALAN:.3f} m2, en büyük CL {tepe:.2f}, tutunma hızı {math.sqrt(2 * M * G / (ayar['rho_air'] * ALAN * tepe)):.1f} m/s")
    ek = sum(math.pi / 4 * s[10] ** 2 * s[11] for s in kanatlar)
    print(f"kanatların dikine ek kütlesi: suda {ayar['rho_water'] * ek:.0f} kg, havada {ayar['rho_air'] * ek:.2f} kg\n")


def sekil():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 11, "axes.edgecolor": "#c9c9c9", "text.color": "#222", "axes.labelcolor": "#555",
                         "xtick.color": "#555", "ytick.color": "#555"})
    MAVI, TURUNCU = "#257de0", "#f47230"
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True, constrained_layout=True)
    for e, aci, ad in ((ax[0], 0, "Kanat açık"), (ax[1], KATLI, "Kanat katlı")):
        for s in govde:
            e.add_patch(plt.Rectangle((-s[1] - s[4] / 2, s[0] - s[3] / 2), s[4], s[3], color="#cfd4da", lw=0))
        for s in serit:
            if s[17] == 5:
                continue
            c, b = s[10], s[11]
            kose = [np.array([s[1] + x, s[2] + y, 0]) for x, y in ((c / 4, -b / 2), (c / 4, b / 2), (-3 * c / 4, b / 2), (-3 * c / 4, -b / 2))]
            if s[0]:
                kose = [tasi(p, int(s[0]), aci) for p in kose]
            e.add_patch(plt.Polygon([(-p[1], p[0]) for p in kose], color="#e4e7eb", ec="#b4bac2", lw=0.6))
        am, km = merkezler(aci)
        e.plot(0, am[0], "o", ms=10, color=TURUNCU, mec="white", mew=1.5, zorder=5)
        e.plot(0, km[0], "o", ms=10, color=MAVI, mec="white", mew=1.5, zorder=5)
        for y, yazi, ust in ((am[0], "ağırlık merkezi", 0.16), (km[0], "kaldırma merkezi", -0.14)):
            e.annotate(yazi, (0, y), (0.32, y + ust), va="center", arrowprops=dict(arrowstyle="-", color="#888", lw=0.8))
        e.set_title(f"{ad}: aradaki mesafe {100 * (am[0] - km[0]):.1f} cm", loc="left", fontsize=12)
        e.set_xlim(-1.3, 1.3), e.set_ylim(-1.2, 0.62), e.set_aspect("equal")
        e.spines[["top", "right"]].set_visible(False), e.set_xlabel("m")
    ax[0].set_ylabel("buruna doğru (m)")
    fig.savefig(os.path.join(KOK, "docs", "denge.png"), dpi=130, facecolor="white")

    a = np.linspace(-5, 45, 400)
    cl, cd = katsayilar(np.radians(a))
    fig, e = plt.subplots(figsize=(8.5, 4.2), constrained_layout=True)
    e.axhline(0, color="#c9c9c9", lw=1)
    e.plot(a, cl, color=MAVI, lw=2), e.plot(a, cd, color=TURUNCU, lw=2)
    e.annotate("kaldırma katsayısı $C_L$", (a[330], cl[330]), (30, 1.17)), e.annotate("sürükleme katsayısı $C_D$", (24, 0), (29, 0.3))
    ucus = math.degrees(2 * M * G / (ayar["rho_air"] * ALAN * 18 ** 2) / EGIM + A0)
    e.plot(ucus, np.interp(ucus, a, cl), "o", ms=9, color=MAVI, mec="white", mew=1.5, zorder=5)
    e.annotate("18 m/s düz uçuş", (ucus, np.interp(ucus, a, cl)), (ucus + 5, 0.42), arrowprops=dict(arrowstyle="-", color="#888", lw=0.8))
    tepe = a[np.argmax(cl[:200])]
    e.annotate("akım kopuyor", (tepe, cl[:200].max()), (tepe + 1.5, cl[:200].max() + 0.1))
    e.set_xlabel("hücum açısı (derece)"), e.set_ylim(-0.25, 1.45), e.grid(axis="y", color="#eee"), e.set_axisbelow(True)
    e.spines[["top", "right"]].set_visible(False)
    fig.savefig(os.path.join(KOK, "docs", "kaldirma.png"), dpi=130, facecolor="white")


if __name__ == "__main__":
    ozet()
    if "--sekil" in sys.argv:
        sekil()
    else:
        tablo(sys.argv[1] if len(sys.argv) > 1 else os.path.join(KOK, "kayit", "son", "ucus.csv"))
