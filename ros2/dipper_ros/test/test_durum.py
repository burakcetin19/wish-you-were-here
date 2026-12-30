import os
import sys

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('mavros_msgs')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from dipper_ros.durum_node import su_altinda  # noqa: E402


def test_su_altinda_histerezis():
    assert not su_altinda(0.2, False) and su_altinda(0.35, False)
    assert su_altinda(0.2, True) and not su_altinda(0.05, True)
