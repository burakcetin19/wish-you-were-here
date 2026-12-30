"""MAVROS verisinden kontrol eksenlerine dönüşümler."""
import math
import os
import sys
from types import SimpleNamespace as N

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('mavros_msgs')
pytest.importorskip('dipper_msgs')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from dipper_ros.gecis_node import ned_frd, ruzgar_yonu  # noqa: E402


def test_ruzgar_geldigi_yone_cevrilir():
    # Kuzeybatıdan (315) 5 m/s esen rüzgâr güneydoğuya gider: doğu +, kuzey -
    yon, hiz = ruzgar_yonu(N(x=5 * math.sin(math.radians(135)), y=5 * math.cos(math.radians(135))))
    assert math.degrees(yon) % 360 == pytest.approx(315) and hiz == pytest.approx(5)


def test_tutum_enu_flu_dan_ned_frd_ye():
    # Kuzeye bakan düz araç: ENU'da yaw 90 derece
    R = ned_frd(N(x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)))
    for i in range(3):
        for k in range(3):
            assert R[i][k] == pytest.approx(1.0 if i == k else 0.0, abs=1e-9)
    # Doğuya bakıp burnunu 30 derece kaldıran araç: FLU'da y ekseninde -30
    a = math.radians(-30) / 2
    R = ned_frd(N(x=0.0, y=math.sin(a), z=0.0, w=math.cos(a)))
    assert R[1][0] == pytest.approx(math.cos(math.radians(30))) and R[2][0] == pytest.approx(-0.5)
