"""ROS通信を使わず、新鮮な車輪停止の観測窓を供給する試験用時計。"""

from types import SimpleNamespace as NS
from pathlib import Path
import sys

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))
sys.path.insert(0, str(PACKAGE / 'route_follower'))
from route_follower import follower_core


@pytest.fixture
def stop_clock(monkeypatch):
    clock = NS(now=100.0)
    monkeypatch.setattr(follower_core, 'time', NS(time=lambda: clock.now))
    if 'follower_core' in sys.modules:
        monkeypatch.setattr(sys.modules['follower_core'], 'time', NS(time=lambda: clock.now))

    def settle(core):
        started = clock.now
        core.update_wheel_odometry(0.0, 0.0)
        for step in range(1, 22):
            clock.now = started + step * 0.1
            core.update_wheel_odometry(0.0, 0.0)
        assert core._is_stop_alignment_stopped()

    clock.settle = settle
    return clock
