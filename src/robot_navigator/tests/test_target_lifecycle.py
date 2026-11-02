"""隔離したDDS peerで目標失効・明示再開と実際の速度出力を検証する。

実機ノードは使用しない。実行時は ``unshare -Urn`` と loopback を使用する。
各試験の入出力は固有namespaceに置き、絶対名の診断トピックも隔離する。
"""

from copy import deepcopy
import time
from uuid import uuid4

import pytest
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tc_route_msgs.msg import FollowerState, NavigationStatus, Route

from robot_navigator.robot_navigator_node import RobotNavigator


FOLLOWER_TIMEOUT = 0.15


def is_zero(command):
    return all(value == 0.0 for vector in (command.linear, command.angular)
               for value in (vector.x, vector.y, vector.z))


class NavigatorPeer:
    """自己位置・odom・followerを供給し、ROSから出た指令を記録する。"""

    def __init__(self, navigator, peer, executor):
        self.navigator = navigator
        self.peer = peer
        self.executor = executor
        self.commands = []
        self.statuses = []
        self.state = None
        self.publish_heartbeats = True
        self.legacy_target = None
        self.target = PoseStamped()
        self.target.header.frame_id = 'map'
        self.target.pose.position.x = 10.0
        self.target.pose.orientation.w = 1.0
        self.manual_start_stamp = Time()
        self.route_version = 700
        self.odom_pub = peer.create_publisher(Odometry, 'odom', 10)
        self.pose_pub = peer.create_publisher(
            PoseWithCovarianceStamped, 'localization/pose_enu', 10)
        self.follower_pub = peer.create_publisher(FollowerState, 'follower_state', 10)
        self.legacy_pub = peer.create_publisher(PoseStamped, 'active_target', 10)
        self.route_pub = peer.create_publisher(Route, 'active_route', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        peer.create_subscription(Twist, 'cmd_vel', self.commands.append, 10)
        peer.create_subscription(NavigationStatus, 'navigation_status', self.statuses.append, 10)
        self.input_timer = peer.create_timer(0.02, self.publish_inputs)

    def publish_inputs(self):
        stamp = self.peer.get_clock().now().to_msg()
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.pose.orientation.w = 1.0
        odom = Odometry()
        odom.header.stamp = stamp
        odom.pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)
        self.odom_pub.publish(odom)
        if self.state is not None and self.publish_heartbeats:
            self.publish_follower()
        if self.legacy_target is not None:
            self.legacy_pub.publish(self.legacy_target)

    def publish_follower(self):
        message = FollowerState()
        message.header.stamp = self.peer.get_clock().now().to_msg()
        message.route_version = self.route_version
        message.state = self.state
        # 非走行状態でも残留target/validを意図的に送り、stateを優先して失効するか確かめる。
        message.target_valid = True
        message.target = deepcopy(self.target)
        message.manual_start_stamp = self.manual_start_stamp
        self.follower_pub.publish(message)

    def spin_until(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
            if predicate():
                return
        raise AssertionError(
            f'DDS condition timeout: guard={self.navigator._target_guard.reason!r}, '
            f'goal={self.navigator.current_goal!r}, '
            f'last_status={self.statuses[-1] if self.statuses else None!r}')

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=max(0.0, min(0.01, deadline - time.monotonic())))

    def start_running(self):
        self.spin_until(lambda: all(publisher.get_subscription_count() > 0 for publisher in (
            self.pose_pub, self.odom_pub, self.follower_pub, self.route_pub))
            and self.navigator.cmd_pub.get_subscription_count() > 0)
        route = Route()
        route.header.stamp = self.peer.get_clock().now().to_msg()
        route.header.frame_id = 'map'
        route.version = self.route_version
        self.route_pub.publish(route)
        self.spin_until(lambda: self.navigator.current_route_version == self.route_version
                        and self.navigator.current_pose is not None
                        and self.navigator.current_velocity is not None)
        self.target.header.stamp = self.peer.get_clock().now().to_msg()
        self.state = 'RUNNING'
        self.wait_for_motion()
        assert self.navigator._target_guard.valid

    def wait_for_motion(self):
        command_count = len(self.commands)
        self.spin_until(lambda: self.navigator.current_goal is not None
                        and any(command.linear.x > 0.0
                                for command in self.commands[command_count:]))

    def wait_for_stop(self, reason):
        command_count = len(self.commands)
        status_count = len(self.statuses)
        self.spin_until(lambda: self.navigator.current_goal is None
                        and self.navigator._target_guard.reason == reason
                        and any(is_zero(command) for command in self.commands[command_count:])
                        and any(status.reason == reason for status in self.statuses[status_count:]))
        assert not self.navigator._target_guard.valid

    def assert_stopped_for(self, duration):
        # wait_for_stopで到着済みのゼロ指令より後を検査する。
        command_count = len(self.commands)
        self.spin_for(duration)
        assert self.navigator.current_goal is None
        assert self.commands[command_count:], '停止中もゼロ指令を周期配信する必要がある'
        assert all(is_zero(command) for command in self.commands[command_count:])

    def acknowledge_resume(self):
        self.manual_start_stamp = self.peer.get_clock().now().to_msg()
        self.target.header.stamp = self.peer.get_clock().now().to_msg()


@pytest.fixture
def navigator_peer(tmp_path):
    namespace = '/target_lifecycle_' + uuid4().hex
    rclpy.init(args=[
        '--ros-args', '--log-level', 'error',
        '-r', '__ns:=' + namespace,
        '-r', '/diagnostics:=' + namespace + '/diagnostics',
        '-r', '/rosout:=' + namespace + '/rosout',
        '-r', '/parameter_events:=' + namespace + '/parameter_events',
        '-p', 'require_motion_limits:=false',
        '-p', 'follower_timeout_sec:=' + str(FOLLOWER_TIMEOUT),
        '-p', 'log_csv_path:=' + str(tmp_path / 'control.csv'),
    ])
    navigator = peer = executor = None
    try:
        navigator = RobotNavigator()
        peer = rclpy.create_node('navigator_target_peer')
        executor = SingleThreadedExecutor()
        executor.add_node(navigator)
        executor.add_node(peer)
        assert navigator.cmd_vel_topic_name.startswith(namespace + '/')
        yield NavigatorPeer(navigator, peer, executor)
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        for node in (navigator, peer):
            if node is not None:
                if executor is not None:
                    executor.remove_node(node)
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_error_stops_in_callback_and_requires_post_recovery_start_and_target(navigator_peer):
    peer = navigator_peer
    peer.start_running()
    old_target = deepcopy(peer.target)

    # 制御timerを止めても、ERROR受信callback自身が目標を破棄しゼロ指令を出す。
    peer.navigator.timer.cancel()
    peer.state = 'ERROR'
    peer.wait_for_stop('follower_error')
    assert peer.navigator.prev_cmd_vel.linear.x == 0.0
    assert peer.navigator._target_guard.recovery_required

    peer.state = 'RUNNING'
    peer.wait_for_stop('manual_resume_required')
    peer.navigator.timer.reset()
    peer.legacy_target = old_target
    peer.assert_stopped_for(2 * FOLLOWER_TIMEOUT)

    # 復帰後の開始通知だけでは、開始前の目標を再利用できない。
    peer.manual_start_stamp = peer.peer.get_clock().now().to_msg()
    peer.assert_stopped_for(2 * peer.navigator.dt)
    assert peer.navigator._target_guard.reason == 'manual_resume_required'

    peer.target.header.stamp = peer.peer.get_clock().now().to_msg()
    peer.wait_for_motion()
    assert not peer.navigator._target_guard.recovery_required


def test_heartbeat_timeout_revokes_goal_despite_legacy_target_stream(navigator_peer):
    peer = navigator_peer
    peer.start_running()
    peer.legacy_target = deepcopy(peer.target)
    peer.publish_heartbeats = False
    peer.wait_for_stop('follower_timeout')
    elapsed = time.monotonic() - peer.navigator._target_guard.received
    # 失効時刻は最終受信から設定期限＋1制御周期。DDSの観測遅延だけ余裕を取る。
    assert elapsed <= FOLLOWER_TIMEOUT + peer.navigator.dt + 0.15
    assert elapsed <= 1.0 + peer.navigator.dt
    assert not peer.navigator.input_watchdog.stale_inputs(peer.navigator._input_time_seconds())
    assert any(status.state == 'input_stale' and status.reason == 'follower_timeout'
               for status in peer.statuses)
    peer.assert_stopped_for(2 * FOLLOWER_TIMEOUT)

    # 同世代の新しいheartbeatが戻っても、明示開始前には再始動しない。
    peer.publish_heartbeats = True
    peer.wait_for_stop('manual_resume_required')
    peer.assert_stopped_for(2 * peer.navigator.dt)
    peer.acknowledge_resume()
    peer.wait_for_motion()


@pytest.mark.parametrize('state', ['WAITING_STOP', 'WAITING_REROUTE', 'FINISHED'])
def test_nonmoving_state_discards_even_valid_leftover_target(navigator_peer, state):
    peer = navigator_peer
    peer.start_running()
    peer.state = state
    peer.wait_for_stop('follower_' + state.lower())
    peer.assert_stopped_for(2 * FOLLOWER_TIMEOUT)
    assert not peer.navigator._target_guard.recovery_required
