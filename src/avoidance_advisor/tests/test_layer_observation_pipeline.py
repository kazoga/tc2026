"""実producerとconsumerを接続する。ROS通信・CLI・他packageのtest部品は使わない。"""
from collections import deque
from types import MethodType, SimpleNamespace as NS

from builtin_interfaces.msg import Time
from cv_bridge import CvBridge
import pytest
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header

from avoidance_advisor.avoidance_advisor_node import AvoidanceAdvisorNode
from avoidance_advisor.observation_core import layer_observation_error
from lidar_layer_slicer.layer_core import ClearanceConfig, LayerSpec
from lidar_layer_slicer.layer_render_core import ViewConfig
from lidar_layer_slicer.lidar_layer_slicer_node import LidarLayerSlicerNode
from route_follower import follower_core
from route_follower.follower_core import FollowerCore
from route_follower.route_follower_node import RouteFollowerNode


def stamp(seconds):
    ns = round(seconds * 1e9)
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class Pipeline:
    def __init__(self, monkeypatch):
        self.now = 1000.
        clock = lambda: NS(now=lambda: NS(nanoseconds=round(self.now * 1e9)))
        params = {'accumulate_frames': 3, 'accumulate_window_sec': 1., 'scan_half_fov_deg': 90.}
        self.batches = []
        self.producer = NS(
            get_clock=clock, get_parameter=lambda name: NS(value=params[name]),
            _latest_scan=None, _cloud_frames=deque(), _cloud_frame_id='',
            _scan_last_stamp_ns=-1, _cloud_last_stamp_ns=-1, _last_observation_clock_ns=None,
            _base_frame='base_link', _floor_to_base_link_m=.148248, _bridge=CvBridge(),
            _ground_poses=deque(), _ground_last_stamp=-float('inf'),
            _ground=NS(frames=deque(), last=None),
            _transform_to_base=lambda frame, points: points.copy(), _publish_ground=lambda *args: None,
            _layer_specs=lambda: [LayerSpec('urg', 'scan', .25, 0.),
                                  LayerSpec('low', 'point_cloud', .35, .1)],
            _clearance_config=ClearanceConfig, _view_config=lambda: ViewConfig(pixel_pitch=40),
            pub_observation=NS(publish=self.batches.append),
            pub_layers=NS(publish=lambda value: None), pub_view=NS(publish=lambda value: None))
        for name in ('_observation_now_ns', '_store_cloud', '_on_scan', '_on_custom_cloud',
                     '_on_timer', '_scan_points', '_accumulated_cloud'):
            setattr(self.producer, name, MethodType(getattr(LidarLayerSlicerNode, name), self.producer))
        self.advisor = NS(_layer_observation=None)
        monkeypatch.setattr(follower_core, 'time', NS(time=lambda: self.now))
        self.follower = NS(core=FollowerCore(), get_clock=clock)

    def cloud(self, observed):
        self.producer._on_custom_cloud(NS(
            header=Header(stamp=stamp(observed), frame_id='base_link'),
            points=[NS(x=.7, y=.9, z=.35-.148248, reflectivity=100.)]))

    def scan(self):
        self.producer._on_scan(LaserScan(header=Header(stamp=stamp(self.now), frame_id='laser'),
            angle_min=0., angle_increment=.1, ranges=[.8], range_min=.1, range_max=10.))

    def publish(self):
        self.producer._on_timer()
        return self.batches[-1]

    def deliver(self, observation):
        AvoidanceAdvisorNode._on_layer_observation(self.advisor, observation)
        RouteFollowerNode._on_obstacle_layers(self.follower, observation.layers)
        return layer_observation_error(self.advisor._layer_observation, self.now)


def test_fresh_scan_does_not_restore_a_995_second_old_mid_in_the_real_pipeline(monkeypatch):
    pipeline = Pipeline(monkeypatch)
    pipeline.cloud(5.)
    pipeline.scan()
    observation = pipeline.publish()
    assert not pipeline.deliver(observation)
    assert observation.layers.layers[1].point_count == 0
    left, right, fresh = pipeline.follower.core._get_layer_clearance()
    assert fresh and left == right == pytest.approx(3.)


def test_transport_delay_does_not_restart_either_consumer_deadline(monkeypatch):
    pipeline = Pipeline(monkeypatch)
    pipeline.cloud(999.6)
    pipeline.scan()
    observation = pipeline.publish()
    assert not pipeline.deliver(observation)
    assert pipeline.follower.core._get_layer_clearance()[0] == pytest.approx(.5)
    assert pipeline.follower.core._layer_stamp == pytest.approx(999.6)
    pipeline.now = 1000.7
    assert pipeline.deliver(observation) == 'missing_or_stale_observation'
    assert pipeline.follower.core._layer_stamp == pytest.approx(999.6)
    pipeline.now = 1001.61
    assert pipeline.deliver(observation) == 'missing_or_stale_observation'
    assert pipeline.follower.core._get_layer_clearance()[0] == pytest.approx(3.)
    assert pipeline.follower.core._layer_stamp == pytest.approx(1000.)
    pipeline.now = 1002.01
    assert pipeline.deliver(observation) == 'missing_or_stale_observation'
    assert not pipeline.follower.core._get_layer_clearance()[2]


def test_source_expiry_replaces_its_width_then_all_unobserved_withdraws_the_cache(monkeypatch):
    pipeline = Pipeline(monkeypatch)
    pipeline.cloud(999.6)
    pipeline.scan()
    first = pipeline.publish()
    assert not pipeline.deliver(first)
    assert pipeline.follower.core._get_layer_clearance()[0] == pytest.approx(.5)
    pipeline.now = 1001.01
    pipeline.scan()
    second = pipeline.publish()
    assert not pipeline.deliver(second)
    assert second.layers.layers[1].point_count == 0
    assert pipeline.follower.core._get_layer_clearance()[0] == pytest.approx(3.)
    assert first.layers.layers[1].point_count == 1
    pipeline.now = 1002.02
    assert pipeline.deliver(pipeline.publish()) == 'missing_or_stale_observation'
    assert not pipeline.follower.core._get_layer_clearance()[2]


def test_clock_reversal_discards_the_old_epoch_before_new_inputs_are_used(monkeypatch):
    pipeline = Pipeline(monkeypatch)
    pipeline.cloud(1000.)
    pipeline.scan()
    assert not pipeline.deliver(pipeline.publish())
    pipeline.now = 100.
    assert pipeline.deliver(pipeline.publish()) == 'missing_or_stale_observation'
    assert not pipeline.follower.core._get_layer_clearance()[2]
    pipeline.cloud(100.)
    pipeline.scan()
    assert not pipeline.deliver(pipeline.publish())
    assert pipeline.follower.core._layer_stamp == pytest.approx(100.)
