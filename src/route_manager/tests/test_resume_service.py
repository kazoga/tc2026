"""実機ノードなしでDDSサービスとfollower適用まで検証する。"""
import time
from pathlib import Path
import sys
import rclpy
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from tc_route_msgs.msg import DriveModeStatus, FollowerState
from tc_route_msgs.srv import SelectRouteStart
from std_msgs.msg import Bool
sys.path.insert(0, str(Path(__file__).parents[1] / 'route_manager'))
from route_manager.route_manager_node import RouteManagerNode
from route_follower.route_follower_node import RouteFollowerNode
from manager_core import RouteModel, VersionMM, WaypointLite, Pose2D


def test_dds_moving_selection_ack_and_explicit_start():
    rclpy.init(args=['--ros-args', '--log-level', 'warn'])
    manager = follower = observer = None
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        manager = RouteManagerNode()
        manager.timer_once.cancel()
        follower = RouteFollowerNode()
        observer = rclpy.create_node('resume_test_observer')
        for node in (manager, follower, observer):
            executor.add_node(node)
        states = []
        observer.create_subscription(FollowerState, 'follower_state', states.append, 10)
        publishers = [observer.create_publisher(cls, topic, 10) for cls, topic in (
            (DriveModeStatus, 'drive_mode_status'), (Odometry, 'odom'),
            (PoseWithCovarianceStamped, 'localization/pose_enu'))]
        manual = observer.create_publisher(Bool, 'manual_start', 10)
        client = observer.create_client(SelectRouteStart, 'select_route_start')
        route = RouteModel([WaypointLite(label='a', index=0, pose=Pose2D(2, 0)),
                            WaypointLite(label='b', index=1, pose=Pose2D(4, 0), line_stop=True)], VersionMM(1))
        manager.core.route_model = route
        manager._publish_active_route_from_core(route)
        def spin_until(predicate, timeout=6):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                stamp = observer.get_clock().now().to_msg()
                drive = DriveModeStatus(mode=1, output_linear_x=.3, output_angular_z=.4)
                odom = Odometry()
                odom.twist.twist.linear.x = .3
                odom.twist.twist.angular.z = .4
                pose = PoseWithCovarianceStamped()
                for pub, msg in zip(publishers, (drive, odom, pose)):
                    msg.header.stamp = stamp
                    msg.header.frame_id = 'map'
                    pub.publish(msg)
                executor.spin_once(timeout_sec=.02)
                if predicate():
                    return
            raise AssertionError('DDS integration timeout')
        spin_until(lambda: states and states[-1].route_version == 100 and client.service_is_ready())
        spin_until(lambda: manager._resume_guard.check(route, 1) == '')
        future = client.call_async(SelectRouteStart.Request(expected_route_version=100, waypoint_index=1))
        spin_until(future.done)
        assert future.result().success, future.result().message
        version = future.result().route_version
        spin_until(lambda: states and states[-1].route_version == version and states[-1].state == 'IDLE')
        assert states[-1].active_waypoint_index == 1
        assert not states[-1].target_valid
        manual.publish(Bool(data=True))
        spin_until(lambda: states[-1].route_version == version and states[-1].state == 'RUNNING')
        assert states[-1].active_waypoint_index == 1
    finally:
        executor.shutdown(timeout_sec=2)
        if manager is not None:
            manager.core.loop.call_soon_threadsafe(manager.core.loop.stop)
            manager.core._loop_thread.join(2)
        for node in (manager, follower, observer):
            if node is not None:
                node.destroy_node()
        rclpy.shutdown()
