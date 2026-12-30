import os
import re

from dipper_ros.durum import evre_bul, oran, su_altinda

LUA = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'ardupilot', 'scripts', 'dipper_su.lua')


def test_betikteki_her_evre_mesaji_taninir():
    with open(LUA, encoding='utf-8') as f:
        lua = f.read()
    metinler = re.findall(r'(?:gec\("\w+", |bitir\()(?:string\.format\()?"([^"]+)"', lua)
    assert len(metinler) >= 12
    for m in metinler:
        assert evre_bul('DIP: ' + m), m


def test_gecisteki_evre_betikteki_adla_ayni():
    with open(LUA, encoding='utf-8') as f:
        lua = f.read()
    for ad, m in re.findall(r'gec\("(\w+)", (?:string\.format\()?"([^"]+)"', lua):
        assert evre_bul('DIP: ' + m) == ad, m


def test_yabanci_mesaj():
    assert evre_bul('EKF3 IMU0 is using GPS') is None


def test_oran():
    assert (oran(1000), oran(1500), oran(2000), oran(0), oran(2200)) == (0, 0.5, 1, 0, 1)


def test_su_altinda_histerezis():
    assert not su_altinda(0.2, False) and su_altinda(0.2, True) and not su_altinda(0.05, True)
