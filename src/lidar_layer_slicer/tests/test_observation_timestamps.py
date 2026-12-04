"""ROSグラフを起動せず、遅延した観測と同一入力組の配信を確認する。"""
from collections import deque
from types import MethodType, SimpleNamespace as NS

from builtin_interfaces.msg import Time
from cv_bridge import CvBridge
import numpy as np
import pytest
from sensor_msgs.msg import LaserScan, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from lidar_layer_slicer.lidar_layer_slicer_node import LidarLayerSlicerNode


def stamp(seconds):
    nanoseconds = round(seconds * 1e9)
    return Time(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)


def seconds(value):
    return value.sec + value.nanosec * 1e-9


class Scene:
    def __init__(self):
        self.now = 1000.
        self.layers, self.images, self.observations = [], [], []
        params = dict(accumulate_frames=3, accumulate_window_sec=1.,
            scan_layer_name='urg', scan_layer_height_m=.25, scan_half_fov_deg=90.,
            cloud_layer_names=['low', 'mid'], cloud_layer_heights_m=[.35, .50],
            cloud_layer_thickness_m=[.10, .10], forward_range_m=2., robot_width_m=.6,
            side_margin_m=.1, max_offset_m=3., near_x_m=.15,
            view_range_x_m=4., view_range_y_m=2., view_pixel_pitch=40)
        self.node = NS(
            get_parameter=lambda name: NS(value=params[name]),
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=round(self.now * 1e9))),
            _latest_scan=None, _cloud_frames=deque(), _cloud_frame_id='',
            _scan_last_stamp_ns=-1, _cloud_last_stamp_ns=-1,
            _last_observation_clock_ns=None, _base_frame='base_link',
            _floor_to_base_link_m=.148248, _bridge=CvBridge(),
            _ground_poses=deque(), _ground_last_stamp=-float('inf'),
            _ground=NS(frames=deque(), last=None),
            _transform_to_base=lambda frame, points: points.copy(),
            _publish_ground=lambda *args: None,
            pub_layers=NS(publish=self.layers.append),
            pub_view=NS(publish=self.images.append),
            pub_observation=NS(publish=self.observations.append))
        for name in ('_observation_now_ns', '_store_cloud', '_on_scan', '_on_custom_cloud',
                     '_on_point_cloud2', '_on_timer', '_layer_specs', '_clearance_config',
                     '_view_config', '_scan_points', '_accumulated_cloud'):
            setattr(self.node, name, MethodType(getattr(LidarLayerSlicerNode, name), self.node))

    def scan(self, observed=None, distance=.8):
        self.node._on_scan(LaserScan(header=Header(stamp=stamp(self.now if observed is None else observed)),
            angle_min=0., angle_increment=.1, ranges=[distance], range_min=.1, range_max=10.))

    def cloud(self, observed=None, pointcloud2=False, x=.7):
        header = Header(stamp=stamp(self.now if observed is None else observed), frame_id='base_link')
        xyz = [x, 0., .35-self.node._floor_to_base_link_m]
        if pointcloud2:
            fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(('x', 'y', 'z'))]
            self.node._on_point_cloud2(point_cloud2.create_cloud(header, fields, [xyz]))
        else:
            self.node._on_custom_cloud(NS(header=header,
                points=[NS(x=xyz[0], y=xyz[1], z=xyz[2], reflectivity=100.)]))

    def publish(self):
        self.node._on_timer()
        return {layer.name: layer for layer in self.layers[-1].layers}


@pytest.mark.parametrize('pointcloud2', [False, True])
def test_995_second_old_cloud_cannot_become_a_current_observation(pointcloud2):
    scene = Scene()
    scene.cloud(5., pointcloud2=pointcloud2)
    layers = scene.publish()
    assert layers['low'].point_count == 0
    assert seconds(layers['low'].observation_start_stamp) == 0.
    assert seconds(scene.layers[-1].header.stamp) == 0.
    assert scene.layers[-1].accumulated_frames == 0


@pytest.mark.parametrize('old_source', ['scan', 'cloud'])
def test_fresh_other_source_does_not_restore_an_expired_layer(old_source):
    scene = Scene()
    scene.scan()
    scene.cloud()
    assert all(scene.publish()[name].point_count for name in ('urg', 'low'))
    scene.now += 1.01
    if old_source == 'scan':
        scene.cloud()
    else:
        scene.scan()
    layers = scene.publish()
    old_layer, fresh_layer = ('urg', 'low') if old_source == 'scan' else ('low', 'urg')
    assert layers[old_layer].point_count == 0
    assert seconds(layers[old_layer].observation_start_stamp) == 0.
    assert seconds(layers[old_layer].observation_end_stamp) == 0.
    assert layers[fresh_layer].point_count > 0
    assert seconds(scene.layers[-1].header.stamp) == pytest.approx(scene.now)


def test_accumulation_preserves_oldest_and_newest_source_times():
    scene = Scene()
    for observed in (999.3, 999.6, 999.9):
        scene.cloud(observed)
    scene.scan(1000.)
    layers = scene.publish()
    assert seconds(layers['low'].observation_start_stamp) == pytest.approx(999.3)
    assert seconds(layers['low'].observation_end_stamp) == pytest.approx(999.9)
    assert seconds(layers['urg'].observation_start_stamp) == 1000.
    assert seconds(layers['urg'].observation_end_stamp) == 1000.
    assert scene.layers[-1].accumulated_frames == 3
    assert scene.layers[-1].accumulated_span_s == pytest.approx(.6)
    assert seconds(scene.layers[-1].header.stamp) == 1000.
    scene.now = 1000.31
    layers = scene.publish()
    assert seconds(layers['low'].observation_start_stamp) == pytest.approx(999.6)
    assert scene.layers[-1].accumulated_frames == 2
    assert scene.layers[-1].accumulated_span_s == pytest.approx(.3)


def test_repeated_and_out_of_order_samples_do_not_replace_or_extend_evidence():
    scene = Scene()
    scene.cloud(999.5)
    scene.scan(999.5)
    scene.cloud(999.5, x=9.)
    scene.scan(999.5, distance=9.)
    scene.cloud(999.4, x=8.)
    scene.scan(999.4, distance=8.)
    layers = scene.publish()
    assert scene.layers[-1].accumulated_frames == 1
    assert layers['low'].nearest_x_m == pytest.approx(.7)
    assert layers['urg'].nearest_x_m == pytest.approx(.8)
    scene.now = 1000.51
    scene.cloud(999.5)
    scene.scan(999.5)
    assert all(layer.point_count == 0 for layer in scene.publish().values())
    assert scene.layers[-1].accumulated_frames == 0


@pytest.mark.parametrize('source', ['scan', 'cloud'])
@pytest.mark.parametrize('observed', [0., 998., 1000.200000001])
def test_zero_old_and_excessively_future_source_times_are_rejected(source, observed):
    scene = Scene()
    getattr(scene, source)(observed)
    assert all(layer.point_count == 0 for layer in scene.publish().values())


def test_small_future_tolerance_preserves_the_original_observation_time():
    scene = Scene()
    scene.cloud(1000.2)
    layers = scene.publish()
    assert layers['low'].point_count == 1
    assert seconds(layers['low'].observation_end_stamp) == pytest.approx(1000.2)


def test_clock_reversal_discards_previous_epoch_and_accepts_new_samples():
    scene = Scene()
    scene.cloud()
    scene.scan()
    scene.node._ground.frames.append(('old', None))
    scene.node._ground.last = ('old', None)
    scene.node._ground_poses.append('old pose')
    scene.now = 100.
    assert all(layer.point_count == 0 for layer in scene.publish().values())
    assert not scene.node._ground.frames and not scene.node._ground_poses
    assert scene.node._ground.last is None
    scene.cloud()
    scene.scan()
    assert all(scene.publish()[name].point_count for name in ('urg', 'low'))


def test_paused_ros_clock_does_not_use_wall_time_to_age_the_observation():
    scene = Scene()
    scene.cloud()
    scene.scan()
    scene.publish()
    scene.publish()
    assert scene.layers[-1].accumulated_frames == 1
    assert seconds(scene.layers[-1].header.stamp) == scene.now


def test_atomic_observation_contains_the_same_numbers_and_image_as_display_topics():
    scene = Scene()
    scene.cloud(999.8)
    scene.scan()
    scene.publish()
    observation = scene.observations[-1]
    assert observation.layers == scene.layers[-1]
    assert observation.image == scene.images[-1]
    assert observation.image.header == observation.layers.header
    scene.now += 2.
    scene.publish()
    assert seconds(scene.observations[-1].layers.header.stamp) == 0.
    assert all(layer.point_count == 0 for layer in scene.observations[-1].layers.layers)
    assert observation.layers.layers[0].point_count > 0


@pytest.mark.parametrize('invalid', [float('nan'), float('inf')])
def test_non_finite_source_time_is_not_replaced_by_the_clock(invalid):
    scene = Scene()
    header = NS(stamp=NS(sec=invalid, nanosec=0), frame_id='base_link')
    scene.node._on_custom_cloud(NS(header=header,
        points=[NS(x=.7, y=0., z=.2, reflectivity=100.)]))
    assert all(layer.point_count == 0 for layer in scene.publish().values())
