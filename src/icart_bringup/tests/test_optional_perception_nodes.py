"""実機・外部AIを使わず、付帯ノードの型・DDS入出力・無効化を検証する。"""
import os
from pathlib import Path
import subprocess
import sys


def test_layer_output_and_disabled_advisor_action():
    """仮想PointCloud2から層を配信し、enabled=falseの助言要求は拒否する。"""
    script = r'''
import time
from uuid import uuid4
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tc_perception_msgs.msg import ObstacleLayers
from tc_route_msgs.action import RequestAvoidanceAdvice
from lidar_layer_slicer.lidar_layer_slicer_node import LidarLayerSlicerNode
from avoidance_advisor.avoidance_advisor_node import AvoidanceAdvisorNode

namespace = '/optional_nodes_' + uuid4().hex
rclpy.init(args=['--ros-args', '--log-level', 'error', '-r', '__ns:=' + namespace,
    '-r', '/diagnostics:=' + namespace + '/diagnostics',
    '-r', '/tf:=' + namespace + '/tf', '-r', '/tf_static:=' + namespace + '/tf_static',
    '-r', '/rosout:=' + namespace + '/rosout',
    '-r', '/parameter_events:=' + namespace + '/parameter_events',
    '-p', 'cloud_message_type:=pointcloud2', '-p', 'enabled:=false'])
slicer = advisor = peer = executor = None
try:
    slicer = LidarLayerSlicerNode()
    advisor = AvoidanceAdvisorNode()
    peer = rclpy.create_node('optional_nodes_peer')
    executor = SingleThreadedExecutor()
    for node in (slicer, advisor, peer):
        executor.add_node(node)
    layers = []
    peer.create_subscription(ObstacleLayers, 'obstacle/layers', layers.append, qos_profile_sensor_data)
    cloud = peer.create_publisher(PointCloud2, 'points', qos_profile_sensor_data)
    client = ActionClient(peer, RequestAvoidanceAdvice, 'request_avoidance_advice')
    def spin_until(predicate):
        deadline = time.monotonic() + 5.
        while time.monotonic() < deadline:
            message = create_cloud_xyz32(Header(frame_id='base_link'), [[.5, 0., .35-.148248]])
            message.header.stamp = peer.get_clock().now().to_msg()
            cloud.publish(message)
            executor.spin_once(timeout_sec=.02)
            if predicate():
                return
        raise AssertionError('付帯ノードのDDS応答待ちが期限切れ')
    spin_until(lambda: layers and any(layer.name == 'low' and layer.point_count > 0
                                     for layer in layers[-1].layers)
               and advisor._layer_observation is not None and client.server_is_ready())
    assert layers[-1].header.frame_id == 'base_link'
    observation = advisor._layer_observation
    assert observation.layers.header == observation.image.header
    low = next(layer for layer in observation.layers.layers if layer.name == 'low')
    assert low.point_count > 0 and low.observation_start_stamp.sec > 0
    start, end = low.observation_start_stamp, low.observation_end_stamp
    assert (start.sec, start.nanosec) <= (end.sec, end.nanosec)
    future = client.send_goal_async(RequestAvoidanceAdvice.Goal())
    spin_until(future.done)
    assert not future.result().accepted
    assert not advisor._runner.busy
finally:
    if executor is not None:
        executor.shutdown(timeout_sec=2.)
    for node in (slicer, advisor, peer):
        if node is not None:
            node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
'''
    root = Path(__file__).resolve().parents[3]
    paths = [str(root/'src'/package) for package in ('lidar_layer_slicer', 'avoidance_advisor')]
    paths.append(os.environ.get('PYTHONPATH', ''))
    environment = dict(os.environ, ROS_DOMAIN_ID='194', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                       PYTHONPATH=os.pathsep.join(paths))
    subprocess.run([sys.executable, '-c', script], env=environment, check=True, timeout=20)
