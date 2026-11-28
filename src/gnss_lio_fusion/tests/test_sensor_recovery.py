"""方位の観測時刻と相対運動の再捕捉を検証する。"""

from pathlib import Path
import sys
import threading

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/gnss_lio_fusion'))
sys.path.insert(0, str(ROOT / 'src/rtk_gps_um982/third_party/UM982-RTK-GPS-Library'))

from gnss_lio_fusion.motion_guard_core import MotionGuard  # noqa: E402


def test_position_retains_independent_heading_timestamp() -> None:
    """GGAとHEADINGAの観測時刻を独立して保持する。"""
    from um982.client import UM982Client
    from um982.types import GGAData, UniheadingData

    client = UM982Client.__new__(UM982Client)
    client._data_lock = threading.Lock()
    client._rmc = None
    client._gga = GGAData(36., 140., 10., 4, 20, .7, 0., '', 1000., '')
    client._uniheading = UniheadingData(.15, 90., 0., 1., 1., '', 20, 20, 20, 20, 900.)

    position = client.get_position()

    assert position.heading_timestamp == 900.
    assert position.timestamp == 1000.


def test_motion_guard_recovers_after_inputs_return_to_normal() -> None:
    """入力が正常化したら相対運動の採用が再開することを確認する.

    0.2 秒で車輪が欠測し、0.3 秒で LIO がジャンプして車輪が復帰する。0.4 秒以降は
    両入力が正常である。望ましい挙動は、採用時刻が 0.2 秒で止まらず進むことである。
    """
    guard = MotionGuard()
    samples = [
        (0., [0, 0, 0], [0, 0, 0]),
        (.1, [.05, 0, 0], [.05, 0, 0]),
        (.2, [.1, 0, 0], None),
        (.3, [10, 0, 0], [.15, 0, 0]),
    ]
    samples += [
        (i / 10, [10 + (i - 3) * .05, 0, 0], [i * .05, 0, 0])
        for i in range(4, 51)
    ]
    for stamp, lio, wheel in samples:
        out = guard.select(stamp, np.array(lio), None if wheel is None else np.array(wheel))
        if stamp == .3:
            assert out is None and guard.stamp == .2
            assert guard.select(.25, np.zeros(3), np.zeros(3)) is None
        elif stamp >= .4:
            assert out == pytest.approx([.1 + (stamp - .3) * .5, 0., 0.])

    assert guard.stamp == 5.
    assert guard.source == 'LIO'
