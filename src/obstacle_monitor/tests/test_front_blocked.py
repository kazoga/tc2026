"""前方閉塞判定の境界挙動を固定する。ROS グラフも LiDAR も使わない。

`_is_front_blocked` は self を参照しない純粋な判定であり、非束縛メソッドとして呼べる。
"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from obstacle_monitor.obstacle_monitor_node import ObstacleMonitorNode

ROBOT_WIDTH_M = 0.6
STOP_DIST_M = 0.75


def test_empty_points_are_reported_as_clear() -> None:
    """点が 1 つも無いとき、未観測ではなく空き領域として報告される.

    返り値は blocked=False、clearance=inf である。LiDAR が何も返さない状態と、
    前方が実際に空いている状態を区別する品質フラグは無い。入力途絶を
    閉塞なしと解釈するため、購読側は鮮度を別途監視する必要がある。
    """
    blocked, clearance = ObstacleMonitorNode._is_front_blocked(
        None, np.empty((0, 2)), ROBOT_WIDTH_M, STOP_DIST_M
    )

    assert blocked is False
    assert np.isinf(clearance)


def test_point_inside_band_within_stop_distance_blocks() -> None:
    """車幅帯の内側かつ停止距離以内に点があれば閉塞と判定する."""
    points = np.array([[0.5, 0.0]])

    blocked, clearance = ObstacleMonitorNode._is_front_blocked(
        None, points, ROBOT_WIDTH_M, STOP_DIST_M, min_points=1
    )

    assert blocked is True
    assert clearance <= STOP_DIST_M


def test_point_outside_band_does_not_block() -> None:
    """車幅帯の外側の点は、停止距離以内にあっても閉塞と判定しない."""
    points = np.array([[0.5, ROBOT_WIDTH_M]])

    blocked, _ = ObstacleMonitorNode._is_front_blocked(
        None, points, ROBOT_WIDTH_M, STOP_DIST_M, min_points=1
    )

    assert blocked is False


@pytest.mark.parametrize('count, expected_blocked', [(4, False), (5, True)])
def test_default_minimum_requires_five_points_inside_band(
    count: int, expected_blocked: bool,
) -> None:
    """帯内点数が既定の最小点数に達した場合だけ距離を評価する。"""
    points = np.array([[0.5, 0.0]] * count)

    blocked, clearance = ObstacleMonitorNode._is_front_blocked(
        None, points, ROBOT_WIDTH_M, STOP_DIST_M
    )

    assert blocked is expected_blocked
    if expected_blocked:
        assert clearance == 0.5
    else:
        assert np.isinf(clearance)


@pytest.mark.parametrize('inside_count', [1, 4, 5])
def test_outside_points_do_not_change_band_count_or_distance(inside_count: int) -> None:
    """帯外の点で不足点数を補ったり、帯内の距離分位点を変えたりしない。"""
    inside = np.array([[0.5, 0.0]] * inside_count)
    outside = np.array([[0.25, ROBOT_WIDTH_M], [0.25, -ROBOT_WIDTH_M]] * 10)

    without_outside = ObstacleMonitorNode._is_front_blocked(
        None, inside, ROBOT_WIDTH_M, STOP_DIST_M
    )
    with_outside = ObstacleMonitorNode._is_front_blocked(
        None, np.vstack((inside, outside)), ROBOT_WIDTH_M, STOP_DIST_M
    )

    assert with_outside == without_outside


@pytest.mark.parametrize('side', [-1.0, 1.0])
def test_band_boundary_is_included_in_minimum_point_count(side: float) -> None:
    """左右の帯端を含めて5点を数え、端の直外の点は数えない。"""
    inside = np.array([[0.5, 0.0]] * 4)
    half_width = ROBOT_WIDTH_M / 2.0
    boundary = np.array([[0.5, side * half_width]])
    outside = np.array([[0.5, side * np.nextafter(half_width, np.inf)]])

    on_boundary = ObstacleMonitorNode._is_front_blocked(
        None, np.vstack((inside, boundary)), ROBOT_WIDTH_M, STOP_DIST_M
    )
    beyond_boundary = ObstacleMonitorNode._is_front_blocked(
        None, np.vstack((inside, outside)), ROBOT_WIDTH_M, STOP_DIST_M
    )

    assert on_boundary == (True, 0.5)
    assert beyond_boundary[0] is False
    assert np.isinf(beyond_boundary[1])


def test_no_points_inside_band_are_reported_as_clear() -> None:
    """抽出点が5点以上あっても帯内に点が無ければ非閉塞・距離inf。"""
    points = np.array([[0.5, ROBOT_WIDTH_M]] * 5)

    blocked, clearance = ObstacleMonitorNode._is_front_blocked(
        None, points, ROBOT_WIDTH_M, STOP_DIST_M
    )

    assert blocked is False
    assert np.isinf(clearance)


@pytest.mark.parametrize(
    'percentile, expected_blocked, expected_clearance',
    [(25.0, True, STOP_DIST_M), (50.0, False, 0.9)],
)
def test_percentile_distance_controls_stop_threshold(
    percentile: float, expected_blocked: bool, expected_clearance: float,
) -> None:
    """最短距離ではなく指定分位点を評価し、停止距離と等しい値は閉塞とする。"""
    points = np.array([[x, 0.0] for x in (0.5, STOP_DIST_M, 0.9, 1.1, 1.2)])

    blocked, clearance = ObstacleMonitorNode._is_front_blocked(
        None, points, ROBOT_WIDTH_M, STOP_DIST_M, percentile=percentile
    )

    assert blocked is expected_blocked
    assert clearance == expected_clearance


@pytest.mark.parametrize(
    'distance, expected_blocked',
    [(STOP_DIST_M, True), (np.nextafter(STOP_DIST_M, np.inf), False)],
)
def test_default_percentile_preserves_inclusive_stop_threshold(
    distance: float, expected_blocked: bool,
) -> None:
    """既定5%分位点でも停止距離を含み、その直外は閉塞としない。"""
    points = np.array([[distance, 0.0]] * 5)

    blocked, clearance = ObstacleMonitorNode._is_front_blocked(
        None, points, ROBOT_WIDTH_M, STOP_DIST_M
    )

    assert blocked is expected_blocked
    assert clearance == distance
