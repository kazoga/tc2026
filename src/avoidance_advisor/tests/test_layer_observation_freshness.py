"""画像と数値の一括受信、元の観測時刻、通信遅延を確認する。外部推論は行わない。"""

from types import SimpleNamespace as NS
from threading import Lock

import pytest
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image
from tc_perception_msgs.msg import ObstacleLayer, ObstacleLayerObservation

from avoidance_advisor.avoidance_advisor_node import AvoidanceAdvisorNode
from avoidance_advisor.observation_core import layer_observation_error
from avoidance_advisor.advice_core import AdviceRequest


def stamp(seconds):
    ns = round(seconds * 1e9)
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


def observation(start=99.5, end=99.9):
    value = ObstacleLayerObservation()
    value.layers.header.frame_id = value.image.header.frame_id = 'base_link'
    value.layers.header.stamp = value.image.header.stamp = stamp(end)
    layer = ObstacleLayer(name='low', source='point_cloud', point_count=5)
    layer.observation_start_stamp = stamp(start)
    layer.observation_end_stamp = stamp(end)
    value.layers.layers = [layer]
    return value


def test_delayed_cloud_cannot_borrow_a_fresh_header_or_scan():
    value = observation(start=5., end=5.)
    value.layers.header.stamp = value.image.header.stamp = stamp(1000.)
    scan = ObstacleLayer(name='urg', source='scan', point_count=5)
    scan.observation_start_stamp = scan.observation_end_stamp = stamp(1000.)
    value.layers.layers.append(scan)
    assert layer_observation_error(value, 1000.) == 'missing_or_stale_observation'


def test_oldest_accumulated_frame_must_be_fresh_even_with_a_new_latest_frame():
    assert layer_observation_error(observation(98.9, 99.9), 100.)
    assert not layer_observation_error(observation(99., 99.9), 100.)


def test_transport_delay_and_repeated_delivery_do_not_restart_expiration():
    value = observation()
    node = NS(_layer_observation=None)
    for now in (100., 100.4, 100.6):
        AvoidanceAdvisorNode._on_layer_observation(node, value)
        assert bool(layer_observation_error(node._layer_observation, now)) == (now > 100.5)


def test_unobserved_source_does_not_hide_a_valid_source():
    value = observation()
    value.layers.layers.append(ObstacleLayer(name='urg', source='scan', point_count=0))
    assert not layer_observation_error(value, 100.)


@pytest.mark.parametrize('invalid', ['empty', 'zero', 'reversed', 'future',
                                     'frame', 'image_frame', 'image_stamp', 'header'])
def test_invalid_snapshot_is_not_accepted(invalid):
    value = observation()
    layer = value.layers.layers[0]
    if invalid == 'empty':
        layer.point_count = 0
    elif invalid == 'zero':
        layer.observation_start_stamp = Time()
    elif invalid == 'reversed':
        layer.observation_start_stamp = stamp(100.)
    elif invalid == 'future':
        value = observation(100.3, 100.3)
    elif invalid == 'frame':
        value.layers.header.frame_id = 'laser'
    elif invalid == 'image_frame':
        value.image.header.frame_id = 'laser'
    elif invalid == 'image_stamp':
        value.image.header.stamp = stamp(99.8)
    elif invalid == 'header':
        value.layers.header.stamp = value.image.header.stamp = stamp(99.8)
    assert layer_observation_error(value, 100.)


def test_an_atomic_callback_replaces_image_and_numbers_together():
    first, second = observation(99.1, 99.5), observation(99.6, 99.9)
    first.image.data = [1]
    second.image.data = [2]
    node = NS(_layer_observation=None)
    AvoidanceAdvisorNode._on_layer_observation(node, first)
    snapshot = node._layer_observation
    AvoidanceAdvisorNode._on_layer_observation(node, second)
    assert list(snapshot.image.data) == [1]
    assert snapshot.layers.layers[0].observation_start_stamp == stamp(99.1)
    assert list(node._layer_observation.image.data) == [2]


def test_stale_observation_finishes_before_image_encoding_or_cli():
    node = NS(_layer_observation=observation(5., 5.),
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=1000000000000)),
              _finish=lambda handle, advice, reason, identifier: reason)
    assert AvoidanceAdvisorNode._execute(node, NS(request=NS())) == 'missing_or_stale_observation'


def test_preparation_cannot_age_a_valid_observation_into_a_cli_request():
    clock = NS(now=100.)
    camera = Image()
    camera.header.stamp = stamp(100.)
    invoked = []

    def encode(message, files, name):
        if name == 'layers.png':
            clock.now += 1.
        return name

    node = NS(_layer_observation=observation(), _camera_image=camera,
              _camera_lock=Lock(), _camera_history=[camera], _scan_history=[], _pose_history=[],
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=round(clock.now * 1e9))),
              get_parameter=lambda name: NS(value=2.),
              _select_camera_history=lambda images: images,
              _build_request=lambda goal, layers: AdviceRequest(),
              _encode_image=encode,
              _message_age_sec=lambda message: clock.now - (
                  message.header.stamp.sec + message.header.stamp.nanosec * 1e-9),
              _publish_feedback=lambda *args: None,
              _runner=NS(start=lambda *args, **kwargs: invoked.append(True)),
              _finish=lambda handle, advice, reason, identifier: reason)
    result = AvoidanceAdvisorNode._execute(node, NS(request=NS(purpose='classify')))
    assert result == 'missing_or_stale_observation'
    assert not invoked
