"""観測時刻を保持した幅制約と、未観測・期限切れでの解除を確認する。"""

from types import SimpleNamespace as NS

import pytest
from builtin_interfaces.msg import Time
from tc_perception_msgs.msg import ObstacleLayer, ObstacleLayers
from route_follower import follower_core
from route_follower.follower_core import FollowerCore
from route_follower.route_follower_node import RouteFollowerNode


def stamp(seconds):
    ns = round(seconds * 1e9)
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


def layer(start=99.2, end=99.8, left=.4, right=.5):
    value = ObstacleLayer(name='low', source='point_cloud', point_count=5,
                          available_left_offset_m=left, available_right_offset_m=right)
    value.observation_start_stamp, value.observation_end_stamp = stamp(start), stamp(end)
    return value


def harness(monkeypatch):
    clock = NS(now=100.)
    monkeypatch.setattr(follower_core, 'time', NS(time=lambda: clock.now))
    core = FollowerCore()
    node = NS(core=core, get_clock=lambda: NS(now=lambda: NS(nanoseconds=round(clock.now * 1e9))))
    return clock, node


def deliver(node, layers, frame='base_link'):
    msg = ObstacleLayers()
    msg.header.frame_id = frame
    msg.header.stamp = stamp(100.)
    msg.layers = layers
    RouteFollowerNode._on_obstacle_layers(node, msg)


def test_width_cache_expires_from_oldest_measurement_not_last_delivery(monkeypatch):
    clock, node = harness(monkeypatch)
    sample = layer()
    deliver(node, [sample])
    assert node.core._layer_stamp == pytest.approx(99.2)
    clock.now = 100.7
    deliver(node, [sample])
    assert node.core._layer_stamp == pytest.approx(99.2)
    clock.now = 101.21
    assert not node.core._get_layer_clearance()[2]


def test_stale_mid_does_not_borrow_the_stamp_of_a_fresh_scan(monkeypatch):
    _, node = harness(monkeypatch)
    scan = layer(99.8, 99.8, left=.8, right=.9)
    scan.source = 'scan'
    deliver(node, [layer(5., 5., left=.1), scan])
    left, right, fresh = node.core._get_layer_clearance()
    assert fresh and left == pytest.approx(.8) and right == pytest.approx(.9)


@pytest.mark.parametrize('invalid', ['empty', 'stale', 'zero', 'reversed', 'future', 'frame'])
def test_invalid_or_empty_observation_withdraws_old_constraint(monkeypatch, invalid):
    _, node = harness(monkeypatch)
    deliver(node, [layer()])
    assert node.core._get_layer_clearance()[2]
    value = layer()
    frame = 'base_link'
    if invalid == 'empty':
        value.point_count = 0
    elif invalid == 'stale':
        value.observation_start_stamp = stamp(97.)
    elif invalid == 'zero':
        value.observation_start_stamp = Time()
    elif invalid == 'reversed':
        value.observation_start_stamp = stamp(99.9)
    elif invalid == 'future':
        value.observation_end_stamp = stamp(100.1)
    elif invalid == 'frame':
        frame = 'laser'
    deliver(node, [value], frame)
    assert not node.core._get_layer_clearance()[2]


def test_all_contributing_widths_keep_the_oldest_age(monkeypatch):
    _, node = harness(monkeypatch)
    deliver(node, [layer(), layer(98.5, 99.9, left=.3, right=.6)])
    left, right, fresh = node.core._get_layer_clearance()
    assert fresh and left == pytest.approx(.3) and right == pytest.approx(.5)
    assert node.core._layer_stamp == pytest.approx(98.5)
