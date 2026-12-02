"""回避に必要な横移動量の算出を固定する。ROS グラフも LiDAR も使わない。

`_calc_avoidance_offset` は静的メソッドであり、ノードを生成せずに呼べる。
"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from obstacle_monitor.obstacle_monitor_node import ObstacleMonitorNode

HALF_WIDTH_M = 0.4
EPS_M = ObstacleMonitorNode._OFFSET_EPS_M
LEFT = 1.0
RIGHT = -1.0


def offset(points: list, side: float) -> float:
    return ObstacleMonitorNode._calc_avoidance_offset(
        np.asarray(points, dtype=np.float32).reshape(-1, 2), HALF_WIDTH_M, side)


def test_no_points_or_clear_band_needs_no_shift() -> None:
    """帯に点が無ければ横移動は不要で 0 を返す."""
    assert offset([], LEFT) == 0.0
    assert offset([[0.5, 1.0], [0.5, -1.0]], RIGHT) == 0.0


def test_empty_side_is_used_with_a_small_shift() -> None:
    """右前方の単独コーンは、点の無い左へ小さく移動すれば帯から外れる.

    点が無い側を回避不可（0）として扱うと、障害物側へ大きく回り込む回避しか残らない。
    """
    cone = [[0.5, -0.28], [0.5, -0.20]]
    left = offset(cone, LEFT)
    right = offset(cone, RIGHT)
    assert left == pytest.approx(-0.20 + HALF_WIDTH_M + EPS_M, abs=1e-6)
    assert right == pytest.approx(0.28 + HALF_WIDTH_M + EPS_M, abs=1e-6)
    assert 0.0 < left < right


def test_shifted_band_excludes_every_point() -> None:
    """返した横移動量の位置では、どの点も帯（端を含む）に入らない."""
    points = [[0.4, 0.1], [0.6, -0.3], [1.2, 0.9], [0.8, -1.4]]
    for side in (LEFT, RIGHT):
        shift = offset(points, side)
        lateral = np.asarray(points)[:, 1] * side
        assert shift > 0.0
        assert not np.any(np.abs(lateral - shift) <= HALF_WIDTH_M)


def test_gap_narrower_than_band_is_skipped() -> None:
    """帯幅に満たない隙間は使わず、その外側の空きを返す."""
    points = [[0.5, 0.0], [0.5, 0.6]]
    assert offset(points, LEFT) == pytest.approx(0.6 + HALF_WIDTH_M + EPS_M, abs=1e-6)


def test_gap_wider_than_band_is_used() -> None:
    """帯幅より広い隙間（2 本のボラードの間など）へ移動できる."""
    points = [[0.5, 0.0], [0.5, 1.0]]
    shift = offset(points, LEFT)
    assert shift == pytest.approx(0.0 + HALF_WIDTH_M + EPS_M, abs=1e-6)
    assert shift + HALF_WIDTH_M < 1.0


def test_no_free_position_within_the_search_limit_is_unavailable() -> None:
    """探索上限までに空きが無い側は回避不可として 0 を返す."""
    wall = [[0.5, y] for y in np.arange(0.0, 3.6, 0.2)]
    assert offset(wall, LEFT) == 0.0
    assert offset(wall, RIGHT) > 0.0
