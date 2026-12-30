#!/usr/bin/env python3
"""Dipper modelini CAD ölçülerinden üretir: mesh (OBJ), kütle/atalet, fizik elemanları, SDF.

Kaynak: "Hava-su aracı (revize)" 3D tasarımı. CAD eksenleri: x sağ, y kuyruğa, z yukarı (mm).
Gazebo gövde ekseni (FLU): X ileri = -y_cad, Y sol = -x_cad, Z yukarı. Birim metre.
Orijin: kanat menteşe hattı ile gövde tüpü ekseninin kesişimi.

Bir ölçüyü veya kütleyi değiştirdikten sonra yeniden çalıştırın:
    python3 tools/generate_model.py
Yalnız numpy gerekir.
"""
import math
import os
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
OUT = os.path.join(ROOT, "models", "dipper")
MESH = os.path.join(OUT, "meshes")

PIVOT_Y = 0.090        # menteşe milinin merkezden uzaklığı
WING_Z = 0.061         # kök plakası üstü
SWEEP_MAX = math.radians(88)
TARGET_VOLUME = 6.88e-3  # m^3, CAD hesabındaki toplam hacim ("Compare endurance" sekmesi)

COLORS = {
    "beyaz": (0.93, 0.94, 0.92), "karbon": (0.13, 0.14, 0.15), "turuncu": (0.94, 0.42, 0.08),
    "metal": (0.62, 0.65, 0.68), "cam": (0.35, 0.55, 0.65),
}


# ---------------------------------------------------------------- geometri
def flu(p):
    p = np.asarray(p, float) / 1000.0
    return np.stack([-p[..., 1], -p[..., 0], p[..., 2]], axis=-1)


def smooth(pts, n=6):
    """Catmull-Rom: CAD'deki spline'ların yaklaşığı."""
    p = np.asarray(pts, float)
    q = np.vstack([2 * p[0] - p[1], p, 2 * p[-1] - p[-2]])
    out = []
    for i in range(1, len(q) - 2):
        for t in np.linspace(0, 1, n, endpoint=False):
            a, b, c, d = q[i - 1], q[i], q[i + 1], q[i + 2]
            out.append(0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t**2
                              + (3 * b - a - 3 * c + d) * t**3))
    out.append(p[-1])
    return np.array(out)


class Mesh:
    def __init__(self):
        self.tris = {}

    def add(self, color, tri):
        self.tris.setdefault(color, []).append(np.asarray(tri, float).reshape(-1, 3, 3))

    def revolve(self, color, prof, n=40):
        """prof: (yarıçap, y_cad) mm; y ekseni etrafında döner."""
        prof = np.asarray(prof, float)
        a = np.linspace(0, 2 * np.pi, n + 1)
        g = np.stack([prof[:, None, 0] * np.cos(a), np.repeat(prof[:, 1:2], n + 1, 1),
                      prof[:, None, 0] * np.sin(a)], -1)
        self.grid(color, g)

    def grid(self, color, g):
        g = flu(g)
        a, b, c, d = g[:-1, :-1], g[1:, :-1], g[1:, 1:], g[:-1, 1:]
        t = np.concatenate([np.stack([a, b, c], -2).reshape(-1, 3, 3),
                            np.stack([a, c, d], -2).reshape(-1, 3, 3)])
        self.add(color, t)

    def loft(self, color, sections):
        """sections: her biri (N,3) kapalı kesit (mm); uçlar yelpaze ile kapanır."""
        s = np.array(sections, float)
        s = np.concatenate([s, s[:, :1]], 1)
        self.grid(color, s)
        for k in (0, -1):
            c = np.repeat(s[k].mean(0)[None], s.shape[1], 0)
            self.grid(color, np.stack([s[k], c]))

    def prism(self, color, poly_xy, z0, z1):
        """xy düzleminde kapalı çokgeni z0..z1 arası uzat (dışbükey varsayılır)."""
        p = np.asarray(poly_xy, float)
        self.loft(color, [np.c_[p, np.full(len(p), z)] for z in (z0, z1)])

    def write(self, name, origin=(0, 0, 0), crease=40):
        """OBJ+MTL: kırışık açısının altındaki yüzlerde yumuşak normal."""
        with open(f"{MESH}/{name}.mtl", "w") as f:
            for c in self.tris:
                r = COLORS[c]
                f.write(f"newmtl {c}\nKa {r[0]} {r[1]} {r[2]}\nKd {r[0]} {r[1]} {r[2]}\n"
                        f"Ks 0.25 0.25 0.25\nNs 40\nd 1\nillum 2\n\n")
        n_tot = 0
        with open(f"{MESH}/{name}.obj", "w") as f:
            f.write(f"mtllib {name}.mtl\no {name}\n")
            base = 1
            for c, lst in self.tris.items():
                t = np.concatenate(lst) - np.asarray(origin)
                fn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
                ar = np.linalg.norm(fn, axis=1)
                ok = ar > 1e-12
                t, fn, ar = t[ok], fn[ok], ar[ok]
                # Yüz yönünü kendi bağlı parçasının dışına çevirmek yerine iki yüzlü çiz
                un = fn / ar[:, None]
                key = np.round(t.reshape(-1, 3) * 1e5).astype(np.int64)
                _, inv = np.unique(key, axis=0, return_inverse=True)
                inv = inv.reshape(-1)
                faces_of = {}
                for i, v in enumerate(inv):
                    faces_of.setdefault(v, []).append(i // 3)
                vn = np.zeros((len(inv), 3))
                cs = math.cos(math.radians(crease))
                for i, v in enumerate(inv):
                    me = un[i // 3]
                    fs = np.array(faces_of[v])
                    s = fs[un[fs] @ me > cs]
                    m = fn[s].sum(0)
                    vn[i] = m / (np.linalg.norm(m) + 1e-15)
                f.write(f"usemtl {c}\n")
                for v in t.reshape(-1, 3):
                    f.write("v %.5f %.5f %.5f\n" % tuple(v))
                for v in vn:
                    f.write("vn %.3f %.3f %.3f\n" % tuple(v))
                for i in range(len(t)):
                    a = base + 3 * i
                    f.write(f"f {a}//{a} {a+1}//{a+1} {a+2}//{a+2}\n")
                base += 3 * len(t)
                n_tot += len(t)
        return n_tot


def orient_outward(prof_or_sections):
    return prof_or_sections


# Kanat profili (kök, x=-35 mm; uç x=1040): CAD'deki noktalar (y, z)
def airfoil(te, le_y, up, te_top, low_te):
    up = np.asarray(up, float)
    top = smooth(np.vstack([[le_y, 0], up]), 4)
    return np.vstack([[te, 0.0], top, [te, te_top]])


ROOT_UP = [[-186.16, 1.602], [-186.16, 3.661], [-179.4, 6.635], [-161.2, 9.724], [-137.8, 10.754],
           [-111.8, 9.152], [-83.2, 5.034], [-57.2, 2.392]]
KOK = airfoil(72.8, -179.4, ROOT_UP, 1.82, 0)


def scaled_section(te, le_flat):
    s = (te - le_flat) / (72.8 + 179.4)
    o = KOK.copy()
    o[:, 0] = te - (72.8 - KOK[:, 0]) * s
    o[:, 1] = KOK[:, 1] * s
    return o


def wing_section(x):
    """x: menteşeden açıklık boyunca mm."""
    if x <= 1040:
        f = (x + 35) / 1075
        return scaled_section(72.8 + f * (51.769 - 72.8), -179.4 + f * (-127.575 + 179.4))
    if x <= 1085:
        f = (x - 1040) / 45
        return scaled_section(51.769 + f * (48.48 - 51.769), -127.575 + f * (-112.54 + 127.575))
    f = (x - 1085) / 25
    return scaled_section(48.48 + f * (40.36 - 48.48), -112.54 + f * (-68.28 + 112.54))


def at_x(sec, x, sgn=1):
    return np.c_[np.full(len(sec), sgn * x), sec]


def sym_foil(le, te, th, n=14):
    """Kuyruk kesiti: (kiriş koordinatı, kalınlık)."""
    u = (1 - np.cos(np.linspace(0, np.pi, n))) / 2
    t = th / 0.2 * (0.2969 * np.sqrt(u) - 0.126 * u - 0.3516 * u**2 + 0.2843 * u**3 - 0.1036 * u**4)
    y = le + (te - le) * u
    return np.vstack([np.c_[y, t], np.c_[y, -t][::-1][1:-1]])


def circle(r, n=32):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.c_[r * np.cos(a), r * np.sin(a)]


def build_meshes():
    os.makedirs(MESH, exist_ok=True)
    tri = {}
    # ---- gövde (sabit parçalar)
    m = Mesh()
    m.revolve("karbon", [[38, -445], [38, 5]])
    m.revolve("metal", [[36.2, -453], [38.2, -452], [38.2, -444]])
    m.revolve("metal", [[38.2, -6], [38.2, 12]])
    m.revolve("turuncu", np.vstack([smooth([[38, -452], [36, -470], [31.4, -489]]), [[24, -489]]]))
    m.revolve("metal", [[0, -497], [22, -497], [25, -494], [25, -470]])
    m.revolve("beyaz", smooth([[38, 12], [35.5, 40], [27, 72], [17, 104], [13.7, 120]]))
    m.revolve("karbon", [[12.5, 118], [12.5, 548]])
    m.revolve("beyaz", smooth([[12.6, 545], [16.6, 575], [18.3, 610], [18.5, 660], [18.6, 703]]))
    fuselage, m = m, Mesh()
    # yönlenen su motoru: motor, nozul (iç ve dış yüz) ve dört kol; mafsal x = -0,703
    m.revolve("metal", [[18, 703], [18, 742], [16, 744], [0, 744]])
    m.revolve("turuncu", np.vstack([[[36.5, 750], [36.5, 778], [37.4, 786], [38.6, 786]],
                                    smooth([[41, 766], [42, 750], [40, 741], [38, 743], [36.5, 750]])]))
    m.revolve("turuncu", [[20.3, 716], [20.3, 742]])
    for k in range(4):
        a = k * math.pi / 2
        c, s = math.cos(a), math.sin(a)
        r = lambda x, z: (x * c - z * s, x * s + z * c)
        for (x0, x1, z0, z1) in [(18.7, 39.2, -1.3, 1.3)]:
            q = [r(x0, z0), r(x1, z0), r(x1, z1), r(x0, z1)]
            m.loft("turuncu", [[[x, y, z] for x, z in q] for y in (739, 749)])
    tri["nozul"] = m.write("nozul", origin=(-0.703, 0, 0))
    m = fuselage
    # karın bölmesi (sonar + kamera)
    half = smooth([[0, -300], [17, -288], [27, -256], [27, -205], [18, -163], [0, -122]], 5)
    pl = np.vstack([half, np.c_[-half[::-1, 0], half[::-1, 1]][1:-1]])
    ctr = np.array([0, -211])
    m.loft("beyaz", [np.c_[ctr + (pl - ctr) * s, np.full(len(pl), z)]
                     for s, z in [(1, -22), (1, -74), (0.95, -79), (0.8, -82)]])
    m.prism("karbon", circle(16) + [0, -203], -84.5, -80)
    m.prism("cam", circle(15) + [0, -256], -83.5, -80)
    # sırt kaplaması
    half = smooth([[0, -188], [20, -172], [29, -130], [30, -60], [29, 0], [22, 40], [16, 66]], 5)
    pl = np.vstack([half, np.c_[-half[::-1, 0], half[::-1, 1]][:-1]])
    m.prism("beyaz", pl, 20, 46)
    # taşıyıcı plaka + pinyon kolu
    m.prism("metal", np.vstack([circle(30, 24)[:7] + [90, 0], circle(30, 24)[6:19] + [-90, 0],
                                circle(30, 24)[18:] + [90, 0]]), 46, 54)
    m.prism("metal", [[-30, -150], [30, -150], [30, 40], [-30, 40]], 46.2, 53.8)
    m.prism("karbon", circle(20, 40) + [35, 95], 54, 61)
    m.prism("metal", np.array([[-16, -23], [16, -23], [16, 23], [-16, 23]]) + [35, 95], 22, 46)
    # GNSS kubbesi ve anten direği
    dome = smooth([[0, -172], [12, -167], [22, -148], [25, -122], [18, -88], [0, -52]], 5)
    a = np.linspace(0, np.pi, 17)
    m.grid("beyaz", np.stack([dome[:, None, 0] * np.cos(a), np.repeat(dome[:, 1:2], 17, 1),
                              54 + dome[:, None, 0] * np.sin(a)], -1))
    half = smooth([[0, -146], [9, -140], [12, -126], [9, -106], [1, -82]], 5)
    m.prism("turuncu", np.vstack([half, np.c_[-half[::-1, 0], half[::-1, 1]][1:-1]]), 60, 149)
    # alt dikey kuyruk (dümenin önü)
    def fin(z):
        f = np.clip((-z - 14) / 211, 0, 1)
        g = np.clip((-z - 225) / 20, 0, 1)
        le = 542.2 + f * (610 - 542.2) + g * 28.8
        te = 728.2 + f * 1.8 - g * 7.2
        return le, te, 5.2 - 1.9 * f - 1.0 * g
    def fin_sec(z, front):
        le, te, th = fin(z)
        s = sym_foil(le, te, th)
        s[:, 0] = np.minimum(s[:, 0], 671) if front else np.maximum(s[:, 0], 674)
        return np.c_[s[:, 1], s[:, 0], np.full(len(s), z)]
    zs = [-16, -56, -110, -170, -225, -245]
    m.loft("turuncu", [fin_sec(z, True) for z in zs])
    tri["govde"] = m.write("govde")

    m = Mesh()
    m.loft("beyaz", [fin_sec(z, False) for z in [-57.5] + zs[2:]])
    tri["dumen"] = m.write("dumen", origin=(-0.672, 0, 0))

    # ---- kanatlar (menteşe miline göre), sağ ve sol
    for side, sgn in (("sag", 1), ("sol", -1)):
        m = Mesh()
        def cut(sec):  # kanatçık boşluğu
            s = sec.copy()
            s[:, 0] = np.minimum(s[:, 0], 14)
            return s
        m.loft("beyaz", [at_x(wing_section(x), x, sgn) for x in (-35, 200, 420, 639)])
        m.loft("beyaz", [at_x(cut(wing_section(x)), x, sgn) for x in (639, 830, 1031)])
        m.loft("turuncu", [at_x(wing_section(x), x, sgn) for x in (1031, 1060, 1085, 1100, 1110)])
        # kök plakası ve dişli yayı
        arc = np.radians(np.linspace(-10, 200, 40))
        plate = np.vstack([np.c_[88 * np.cos(arc[8:]), 88 * np.sin(arc[8:])], [[-10, -150]], [[70, -150]],
                           [[70, 40]]])
        m.loft("karbon", [np.c_[sgn * plate[:, 0], plate[:, 1], np.full(len(plate), z)] for z in (-6, -0.2)])
        m.prism("metal", circle(12, 24), 0, 14)
        tri["kanat_" + side] = m.write("kanat_" + side)
        m = Mesh()
        p = [[641.5, 15.5], [1028.5, 15.5], [1028.5, 52], [641.5, 59.6]]
        m.prism("turuncu", [[sgn * a, b] for a, b in p], 0, 1.6)
        tri["kanatcik_" + side] = m.write("kanatcik_" + side, origin=(-0.014, 0, 0.0008))
        # yatay kuyruk (tam hareketli), menteşe y=640
        m = Mesh()
        secs = [(24, -40.2, 93.8, 4.69), (215, -33.6, 78.4, 3.92), (238, -26, 68, 3.3), (250, -18.2, 55.8, 2.59)]
        out = []
        for x, le, te, th in secs:
            s = sym_foil(640 + le, 640 + te, th)
            out.append(np.c_[np.full(len(s), sgn * x), s])
        m.loft("turuncu", out)
        tri["kuyruk_" + side] = m.write("kuyruk_" + side, origin=(-0.640, 0, 0))

    # ---- pervaneler
    m = Mesh()
    m.revolve("turuncu", np.vstack([[[24, -505], [31, -505]],
                                    smooth([[31, -508], [28.5, -522], [19, -536], [8, -543.5], [0, -545]])]))
    tri["gobek"] = m.write("gobek", origin=(0.513, 0, 0))
    st = [(2, 8, 7, 90), (12, 8, 7, 90), (42, 26, 5, 124), (90, 34, 3.6, 110), (150, 27, 2.6, 103), (203, 10, 1.4, 100)]
    for name, sgn in (("pala_1", 1), ("pala_2", -1)):
        m = Mesh()
        out = []
        for x, w, t, ang in st:
            c = circle(0.5, 14) * [w, t]
            a = math.radians(ang)
            y = c[:, 0] * math.cos(a) - c[:, 1] * math.sin(a)
            z = c[:, 0] * math.sin(a) + c[:, 1] * math.cos(a)
            out.append(np.c_[np.full(len(c), sgn * x), y, sgn * z])
        m.loft("karbon", out)
        tri[name] = m.write(name)
    m = Mesh()
    m.revolve("turuncu", np.vstack([[[0, 751], [9, 751], [9, 773]], smooth([[9, 773], [7.5, 780], [4, 785], [0, 787]])]), 20)
    for k in range(3):
        out = []
        b = k * 2 * math.pi / 3
        for x, w, t, ang in [(6, 18, 3.4, 40), (20, 24, 2.6, 64), (35, 18, 1.6, 75)]:
            c = circle(0.5, 12) * [w, t]
            a = math.radians(ang)
            y = c[:, 0] * math.cos(a) - c[:, 1] * math.sin(a)
            z = c[:, 0] * math.sin(a) + c[:, 1] * math.cos(a)
            X = np.full(len(c), float(x))
            out.append(np.c_[X * math.cos(b) - z * math.sin(b), 762 + y, X * math.sin(b) + z * math.cos(b)])
        m.loft("turuncu", out)
    tri["su_pervanesi"] = m.write("su_pervanesi", origin=(-0.762, 0, 0))
    return tri


# ---------------------------------------------------------------- kütle
# (ad, kütle kg, konum FLU m, kutu boyutu m [x,y,z], kaynak)
# kaynak: C = CAD'de yazılı kütle, H = CAD geometrisi x yoğunluk, T = tahmin (tartınca düzeltin)
BASE_PARTS = [
    ("batarya 7S3P",      1.575, (0.245, 0, 0),      (0.216, 0.066, 0.066), "C"),
    ("hava motoru",       0.290, (0.475, 0, 0),      (0.045, 0.050, 0.050), "C"),
    ("pervane göbeği+pala", 0.092, (0.520, 0, 0),    (0.040, 0.250, 0.040), "C"),
    ("motor sürücüleri",  0.125, (0.393, 0, 0.004),  (0.066, 0.042, 0.030), "C"),
    ("ön kapak",          0.088, (0.446, 0, 0),      (0.020, 0.076, 0.076), "H"),
    ("motor kaportası",   0.017, (0.470, 0, 0),      (0.037, 0.070, 0.070), "H"),
    ("gövde tüpü",        0.239, (0.220, 0, 0),      (0.440, 0.076, 0.076), "H"),
    ("arka kapak",        0.110, (-0.002, 0, 0),     (0.031, 0.076, 0.076), "H"),
    ("aviyonik",          0.230, (0.070, 0, 0),      (0.110, 0.060, 0.050), "T"),
    ("kelepçe x2",        0.100, (0.062, 0, 0.015),  (0.110, 0.082, 0.090), "H"),
    ("taşıyıcı plaka",    0.400, (0.035, 0, 0.050),  (0.190, 0.200, 0.008), "H"),
    ("katlama motoru",    0.165, (-0.097, -0.035, 0.034), (0.066, 0.032, 0.024), "C"),
    ("pinyon+kilitler",   0.070, (-0.040, 0, 0.052), (0.120, 0.120, 0.020), "T"),
    ("sırt kaplaması",    0.120, (0.060, 0, 0.040),  (0.250, 0.060, 0.030), "C"),
    ("GNSS+direk",        0.070, (0.115, 0, 0.090),  (0.100, 0.040, 0.090), "C"),
    ("karın bölmesi",     0.110, (0.211, 0, -0.060), (0.170, 0.054, 0.040), "C"),
    ("sonar",             0.187, (0.203, 0, -0.065), (0.044, 0.044, 0.038), "C"),
    ("kamera",            0.060, (0.256, 0, -0.066), (0.034, 0.034, 0.033), "T"),
    ("kuyruk konisi+servo", 0.170, (-0.050, 0, 0),   (0.100, 0.060, 0.060), "C"),
    ("kuyruk borusu",     0.118, (-0.357, 0, 0),     (0.686, 0.025, 0.025), "H"),
    ("kuyruk bloğu",      0.058, (-0.625, 0, 0),     (0.158, 0.037, 0.037), "C"),
    ("dikey kuyruk",      0.042, (-0.620, 0, -0.110), (0.110, 0.008, 0.200), "C"),
    ("dümen",             0.014, (-0.700, 0, -0.140), (0.055, 0.004, 0.180), "C"),
    ("yatay kuyruk x2",   0.068, (-0.662, 0, 0),     (0.120, 0.480, 0.008), "C"),
    ("su motoru",         0.135, (-0.723, 0, 0),     (0.040, 0.036, 0.036), "C"),
    ("nozul+su pervanesi", 0.040, (-0.760, 0, 0),    (0.045, 0.080, 0.080), "H"),
    ("kablo+cıvata",      0.200, (0.050, 0, 0),      (0.500, 0.050, 0.050), "T"),
]
# Kanat: menteşe miline göre, sağ kanat (y negatif)
WING_PARTS = [
    ("kanat paneli",  0.235, (0.045, -0.490, 0.004), (0.230, 1.075, 0.010), "C"),
    ("kanat ucu",     0.018, (0.035, -1.070, 0.003), (0.150, 0.070, 0.008), "C"),
    ("kanatçık+servo", 0.049, (-0.015, -0.800, 0.0), (0.060, 0.390, 0.006), "H"),
    ("kök plakası",   0.180, (0.030, -0.020, -0.003), (0.190, 0.140, 0.006), "H"),
    ("mil+cıvata",    0.070, (0.020, 0.000, -0.010), (0.080, 0.040, 0.030), "H"),
]


def combine(parts):
    m = sum(p[1] for p in parts)
    c = sum(p[1] * np.array(p[2]) for p in parts) / m
    I = np.zeros((3, 3))
    for _, mi, r, s, _ in parts:
        d = np.array(r) - c
        x, y, z = s
        I += mi / 12 * np.diag([y*y + z*z, x*x + z*z, x*x + y*y]) + mi * (d @ d * np.eye(3) - np.outer(d, d))
    return m, c, I


# ---------------------------------------------------------------- fizik elemanları
def elements():
    """strip = taşıyıcı yüzey dilimi, seg = silindirik gövde dilimi. Hepsi FLU, metre."""
    strips, segs = [], []
    # kanat dilimleri: ctrl 1/2 = sağ/sol kanatçık
    edges = [-0.035, 0.12, 0.28, 0.44, 0.6415, 0.835, 1.0285, 1.11]
    wing_vol = 0.235 / 210
    area_tot = 0
    tmp = []
    for a, b in zip(edges[:-1], edges[1:]):
        s = wing_section((a + b) / 2 * 1000)
        le, te = -s[:, 0].min() / 1000, -s[:, 0].max() / 1000
        ch = le - te
        tmp.append((a, b, le, ch))
        area_tot += ch * (b - a)
    for grp, sgn in ((1, -1), (2, 1)):
        for a, b, le, ch in tmp:
            y = sgn * (a + b) / 2
            ctrl = grp if (a > 0.6 and b < 1.05) else 0
            strips.append(dict(grp=grp, p=(le - 0.25 * ch, y, 0.004), c=(1, 0, 0), n=(0, 0, 1), s=(0, 1, 0),
                               chord=ch, span=b - a, vol=wing_vol * ch * (b - a) / area_tot,
                               a0=-3.0, cm=-0.05, clmax=1.2, ar=9.6, ctrl=ctrl))
    # yatay kuyruk: ctrl 3/4 = sağ/sol
    for ctrl, sgn in ((3, -1), (4, 1)):
        for a, b, ch in ((0.024, 0.09, 0.131), (0.09, 0.155, 0.123), (0.155, 0.25, 0.108)):
            strips.append(dict(grp=0, p=(-0.640 + 0.040 - 0.25 * ch, sgn * (a + b) / 2, 0), c=(1, 0, 0), n=(0, 0, 1),
                               s=(0, 1, 0), chord=ch, span=b - a, vol=0.034 / 210 * (b - a) / 0.226,
                               a0=0, cm=0, clmax=1.0, ar=4.0, ctrl=ctrl))
    # dikey kuyruk (altta): ctrl 5 = dümen
    for a, b, le, ch, ctrl in ((0.016, 0.056, -0.549, 0.180, 0), (0.056, 0.15, -0.570, 0.159, 5),
                               (0.15, 0.245, -0.605, 0.122, 5)):
        strips.append(dict(grp=0, p=(le - 0.25 * ch, 0, -(a + b) / 2), c=(1, 0, 0), n=(0, 1, 0), s=(0, 0, 1),
                           chord=ch, span=b - a, vol=0.056 / 210 * (b - a) / 0.229,
                           a0=0, cm=0, clmax=1.0, ar=3.0, ctrl=ctrl))
    # gövde dilimleri: x, y, z, boy, çap, hacim
    def seg(x0, x1, d, z=0.0, vol=None, y=0.0):
        L = x0 - x1
        segs.append(dict(p=((x0 + x1) / 2, y, z), L=L, D=d, vol=math.pi / 4 * d * d * L if vol is None else vol))
    seg(0.545, 0.490, 0.050)
    for a, b in ((0.490, 0.40), (0.40, 0.30), (0.30, 0.20), (0.20, 0.10), (0.10, -0.012)):
        seg(a, b, 0.076)
    seg(-0.012, -0.066, 0.068)
    seg(-0.066, -0.120, 0.038)
    for a, b in ((-0.120, -0.262), (-0.262, -0.404), (-0.404, -0.545)):
        seg(a, b, 0.025)
    seg(-0.545, -0.703, 0.036)
    seg(-0.703, -0.786, 0.060, vol=6.0e-5)
    seg(0.300, 0.122, 0.052, z=-0.060, vol=2.9e-4)          # karın bölmesi
    seg(0.188, -0.066, 0.045, z=0.045, vol=3.6e-4)          # sırt, plaka, dişli motor
    seg(0.172, 0.052, 0.040, z=0.085, vol=1.0e-4)           # GNSS
    vol = sum(e["vol"] for e in strips + segs)
    # Kalan hacim (kök plakaları, cıvatalar, dolgular) oransal dağıtılır
    k = TARGET_VOLUME / vol
    for e in strips + segs:
        e["vol"] *= k
    return strips, segs, k


def write_params(base, wing, strips, segs):
    f = lambda *v: " ".join("%.6g" % x for x in v)
    I6 = lambda I: (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])
    with open(f"{OUT}/vehicle.params", "w") as o:
        o.write("# tools/generate_model.py tarafından üretildi. Elle değiştirilebilir değerler: tuning.params\n")
        o.write(f"pivot {f(0, PIVOT_Y, WING_Z)}\nsweep_max {f(SWEEP_MAX)}\n")
        o.write(f"base {f(base[0], *base[1], *I6(base[2]))}\n")
        o.write(f"wing {f(wing[0], *wing[1], *I6(wing[2]))}\n")
        for s in strips:
            o.write("strip %d %s %d\n" % (s["grp"], f(*s["p"], *s["n"], *s["s"], s["chord"], s["span"], s["vol"],
                                                      math.radians(s["a0"]), s["cm"], s["clmax"], s["ar"]), s["ctrl"]))
        for s in segs:
            o.write("seg %s\n" % f(*s["p"], s["L"], s["D"], s["vol"]))


# ---------------------------------------------------------------- SDF
def sdf(base, wing):
    def inertial(m, c, I):
        return (f"<inertial><pose>{c[0]:.5f} {c[1]:.5f} {c[2]:.5f} 0 0 0</pose><mass>{m:.5f}</mass><inertia>"
                f"<ixx>{I[0,0]:.7f}</ixx><iyy>{I[1,1]:.7f}</iyy><izz>{I[2,2]:.7f}</izz>"
                f"<ixy>{I[0,1]:.7f}</ixy><ixz>{I[0,2]:.7f}</ixz><iyz>{I[1,2]:.7f}</iyz></inertia></inertial>")

    def visual(n, scale=""):
        return (f"<visual name='{n}'><geometry><mesh><uri>model://dipper/meshes/{n}.obj</uri>{scale}</mesh>"
                f"</geometry></visual>")

    def tiny(m=0.004, i=4e-6):
        return inertial(m, (0, 0, 0), np.eye(3) * i)

    links, joints = [], []

    def child(name, pose, inert, vis, axis, parent="base_link", lo=-1e16, hi=1e16):
        links.append(f"<link name='{name}'><pose relative_to='{parent}'>{pose}</pose>{inert}{vis}</link>")
        joints.append(f"<joint name='{name}_joint' type='revolute'><parent>{parent}</parent><child>{name}</child>"
                      f"<axis><xyz>{axis}</xyz><limit><lower>{lo}</lower><upper>{hi}</upper><effort>1e6</effort></limit>"
                      f"<dynamics><damping>0.0002</damping></dynamics></axis></joint>")

    # hafif hareketli parçaların kütlesi gövdeden düşülür
    n_tiny = 10
    mb = base[0] - n_tiny * 0.004
    links.append("<link name='base_link'>" + inertial(mb, base[1], base[2]) + visual("govde") +
                 "<collision name='tup'><pose>0.02 0 0 0 1.5708 0</pose><geometry><cylinder><radius>0.038</radius>"
                 "<length>1.0</length></cylinder></geometry></collision>"
                 "<collision name='kuyruk'><pose>-0.66 0 -0.11 0 0 0</pose><geometry><box><size>0.12 0.01 0.24</size></box>"
                 "</geometry></collision>"
                 "<sensor name='alt_kamera' type='camera'><pose>0.256 0 -0.087 0 1.5708 0</pose><update_rate>15</update_rate>"
                 "<topic>/dipper/alt_kamera</topic><camera><horizontal_fov>1.22</horizontal_fov><image><width>640</width>"
                 "<height>480</height></image><clip><near>0.03</near><far>300</far></clip></camera></sensor>"
                 "</link>")
    for side, sgn in (("sag", -1), ("sol", 1)):
        c = wing[1] * [1, -sgn, 1]
        I = wing[2].copy()
        if sgn > 0:
            I[0, 1] *= -1; I[1, 0] *= -1; I[1, 2] *= -1; I[2, 1] *= -1
        # sağ kanat geriye: z etrafında negatif dönüş
        lo, hi = (-1.56, 0.02) if sgn < 0 else (-0.02, 1.56)
        child("kanat_" + side, f"0 {sgn*PIVOT_Y} {WING_Z} 0 0 0", inertial(wing[0], c, I), visual("kanat_" + side),
              "0 0 1", lo=lo, hi=hi)
        child("kanatcik_" + side, "-0.014 0 0.0008 0 0 0", tiny(), visual("kanatcik_" + side), "0 1 0",
              parent="kanat_" + side, lo=-0.6, hi=0.6)
        child("kuyruk_" + side, "-0.640 0 0 0 0 0", tiny(), visual("kuyruk_" + side), "0 1 0", lo=-0.6, hi=0.6)
    child("dumen", "-0.672 0 0 0 0 0", tiny(), visual("dumen"), "0 0 1", lo=-0.6, hi=0.6)
    child("gobek", "0.513 0 0 0 0 0", tiny(), visual("gobek"), "1 0 0")
    child("pala_1", "0 -0.026 0 0 0 0", tiny(), visual("pala_1"), "0 0 1", parent="gobek", lo=-1.4, hi=0.05)
    child("pala_2", "0 0.026 0 0 0 0", tiny(), visual("pala_2"), "0 0 1", parent="gobek", lo=-0.05, hi=1.4)
    child("nozul", "-0.703 0 0 0 0 0", tiny(), visual("nozul"), "0 1 0", lo=-0.6, hi=0.6)
    child("su_pervanesi", "-0.059 0 0 0 0 0", tiny(), visual("su_pervanesi"), "1 0 0", parent="nozul")
    body = "\n    ".join(links + joints)
    with open(f"{OUT}/model.sdf", "w") as f:
        f.write(f"""<?xml version='1.0'?>
<!-- tools/generate_model.py tarafından üretildi; elle düzenlemeyin. -->
<sdf version='1.9'>
  <model name='dipper'>
    <self_collide>false</self_collide>
    {body}
    <plugin filename='DipperPlugin' name='dipper::DipperPlugin'>
      <fdm_port>9002</fdm_port>
      <chase_model>takip_kamerasi</chase_model>
    </plugin>
  </model>
</sdf>
""")
    with open(f"{OUT}/model.config", "w") as f:
        f.write("""<?xml version="1.0"?>
<model>
  <name>dipper</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
  <author><name>wish-you-were-here</name></author>
  <description>Katlanır kanatlı hava-su aracı (sabit kanat + su altı)</description>
</model>
""")


def main():
    tri = build_meshes()
    base, wing = combine(BASE_PARTS), combine(WING_PARTS)
    strips, segs, k = elements()
    write_params(base, wing, strips, segs)
    sdf(base, wing)
    m = base[0] + 2 * wing[0]
    S = sum(s["chord"] * s["span"] for s in strips if s["grp"])
    print(f"üçgen: {sum(tri.values())}, kütle {m:.3f} kg, kanat alanı {S:.3f} m2, açıklık {2*(PIVOT_Y+1.11):.2f} m, "
          f"hacim ölçeği {k:.2f}")
    for name, sw in (("açık", 0), ("katlı", SWEEP_MAX)):
        def rot(p, sgn):
            a = sw * (1 if sgn > 0 else -1)
            x, y, z = p
            return np.array([x * math.cos(a) - y * math.sin(a), sgn * PIVOT_Y + x * math.sin(a) + y * math.cos(a), WING_Z + z])
        cg = (base[0] * base[1] + sum(wing[0] * rot(wing[1] * [1, -s, 1], s) for s in (-1, 1))) / m
        cb = sum(e["vol"] * (rot(e["p"], -1 if e.get("grp") == 1 else 1) if e.get("grp") else np.array(e["p"]))
                 for e in strips + segs) / TARGET_VOLUME
        print(f"  {name:6s} AM x={cg[0]:+.3f} z={cg[2]:+.3f} | yüzdürme merkezi x={cb[0]:+.3f} z={cb[2]:+.3f}")
    print(f"  yüzerlik fazlası (tatlı su) %{100*(TARGET_VOLUME*1000/m-1):.0f}")


if __name__ == "__main__":
    main()
