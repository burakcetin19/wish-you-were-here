"""Geçiş kontrolünün ROS'suz testleri: python3 -m pytest ros2/dipper_ros/test"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from dipper_ros.gecis import DAL_VE_BITIR, DAL_YUZ_CIK, SUDAN_KALK, GecisKontrol, Olcum  # noqa: E402

D = math.pi / 180


def R(yatis, yunus, yon):
    """Gövde FRD -> dünya NED (derece)."""
    r, p, y = yatis * D, yunus * D, yon * D
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return ((cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy),
            (cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy),
            (-sp, sr * cp, cr * cp))


def olcum(t, z, yatis=0, yunus=0, yon=0, **k):
    return Olcum(t, z, R(yatis, yunus, yon), k.pop('jiro', (0, 0, 0)), **k)


def yeni(tip, m, **k):
    olaylar = []
    c = GecisKontrol(olay=olaylar.append)
    c.basla(tip, m, **k)
    return c, olaylar


def test_tutum_isaretleri():
    # Yon 0 hedeflenir; araç sapınca kumanda sapmayı geri almalı
    c, _ = yeni(SUDAN_KALK, olcum(0, -3))
    for sapma in ({'yatis': 20}, {'yunus': 20}, {'yon': 20}):
        c.k, c.int_p = type(c.k)(), 0.0
        c.bas_yon, c.dt = 0.0, 0.02
        c._tutum(olcum(1, -3, **sapma), 0, 1)
        if 'yatis' in sapma:
            assert c.k.kanatcik < 0           # sağa yatık -> sola yatır
        elif 'yunus' in sapma:
            assert c.k.sol_kuyruk > 0 and c.k.sag_kuyruk > 0  # burun yukarıda -> burun aşağı (+)
        else:
            assert c.k.dumen < 0              # burun sağda -> sola


def test_dikey_konumda_tekillik_yok():
    c, _ = yeni(SUDAN_KALK, olcum(0, -3))
    for yunus in (88, 89.9, 90):
        c.dt, c.int_p, c.bas_yon = 0.02, 0.0, 0.0
        c._tutum(olcum(1, -1, yunus=yunus), 90, 1)
        assert abs(c.k.kanatcik) < 0.05 and abs(c.k.dumen) < 0.05


def test_komut_hep_sinirda():
    c, _ = yeni(SUDAN_KALK, olcum(0, -3))
    for yatis in range(-180, 181, 45):
        for yunus in range(-90, 91, 30):
            k = c.adim(olcum(0.02, -3, yatis, yunus, 77, jiro=(5, -5, 5)))
            p = k.pwm()
            assert len(p) == 7 and all(1000 <= x <= 2000 for x in p)


def test_havadan_girince_kanat_kapanir_ve_kapali_kalir():
    c, olay = yeni(DAL_YUZ_CIK, olcum(0, 6), derinlik=3.0, sure=5.0)
    t, z = 0.0, 6.0
    while t < 9 and c.evre in ('DUSUS', 'YUZ'):
        t += 0.02
        z = max(-3.0, z - 0.1)
        assert c.adim(olcum(t, z, yunus=-20 if z > 0 else 0, yer_hizi=15, tirmanma=-5)).kanat == 1.0
    assert 'suya giris' in olay and c.evre == 'BATIR'
    assert c.adim(olcum(t + 0.02, -5)).kanat == 1.0


def test_kanat_yalniz_su_ustune_cikinca_acilir():
    c, _ = yeni(SUDAN_KALK, olcum(0, -6))
    c._gec('CIKIS', 'tirman', olcum(0, -6))
    for z, kanat in ((-6, 1), (-1, 1), (-0.3, 1), (-0.1, 0), (0.5, 0)):
        c.evre = 'CIKIS'
        assert c.adim(olcum(1, z, yunus=70)).kanat == kanat


def test_derinlik_isareti():
    c, _ = yeni(DAL_YUZ_CIK, olcum(0, -3))
    c.dt = 0.02
    assert c._derinlik(olcum(1, -5), 3, -15, 20) > 0  # fazla derin -> burun yukarı
    c._gec('YUZ', '', olcum(0, -1))
    assert c._derinlik(olcum(1, -1), 3, -15, 20) < 0


def test_ruzgara_doner():
    c, _ = yeni(SUDAN_KALK, olcum(0, -3), ruzgar_yonu=90.0)
    c.dt = 0.1
    assert not c._ruzgara_don(olcum(0, -3)) and 0 < c.bas_yon < 5 * D
    assert c._ruzgara_don(olcum(0, -3, yon=80))


def test_suya_dusunce_kanat_kapanir():
    c, olay = yeni(SUDAN_KALK, olcum(0, 3))
    c._gec('DEVRIL', '', olcum(0, 3))
    c.adim(olcum(1, 0.1))
    assert c.evre == 'BATIR' and c.adim(olcum(1.02, 0.0)).kanat == 1.0 and any('UYARI' in o for o in olay)


def test_iptal():
    c, _ = yeni(DAL_YUZ_CIK, olcum(0, -3))
    c.vazgec(olcum(1, -3))
    assert c.evre == 'YUZER' and c.sonuc is None
    c, _ = yeni(DAL_VE_BITIR, olcum(0, 10))
    c.vazgec(olcum(1, 10))
    assert c.sonuc == (False, 'iptal')


def test_cikip_geri_duserse_kanat_kapanir_ve_uyarir():
    c, olay = yeni(SUDAN_KALK, olcum(0, -6))
    c._gec('CIKIS', 'tirman', olcum(0, -6))
    for z in (-1, 0.1, 0.5):
        c.adim(olcum(1, z, yunus=60))
    assert c.evre == 'CIKIS' and c.k.kanat == 0
    assert c.adim(olcum(1.1, -0.05, yunus=20)).kanat == 1.0
    assert c.evre == 'BATIR' and any('UYARI' in o for o in olay)


def test_yuzeyde_once_yavaslar_sonra_kanat_acar():
    c, _ = yeni(DAL_VE_BITIR, olcum(0, -3))
    c._gec('YUZER', 'yuzeye cik', olcum(0, -3))
    assert c.adim(olcum(0.1, -2)).kanat == 1.0
    c.adim(olcum(1.0, -0.2))  # yüzeye vardı
    k = c.adim(olcum(1.5, -0.1))
    assert k.kanat == 1.0 and k.su_motoru == 0.0
    assert c.adim(olcum(2.5, -0.1)).kanat == 0.0
