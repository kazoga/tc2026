"""停止点方位合わせを実Core・メッセージ・制御器で結合確認する。

ROSメッセージ型を使用するが、rclpy.init、Node生成、DDS通信は行わない。
閉ループの車体は指令をそのまま積分する理想運動学で、実車の慣性や旋回空間は含まない。
"""

import math
from pathlib import Path
import sys
from types import MethodType, SimpleNamespace as NS

import pytest
import yaml

WORKSPACE = Path(__file__).resolve().parents[3]
for package in ('route_follower', 'robot_navigator'):
    sys.path.insert(0, str(WORKSPACE / 'src' / package))

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose as PoseMsg, PoseWithCovarianceStamped, Twist
from rclpy.time import Time
from std_msgs.msg import Bool
from tc_route_msgs.msg import Route as RouteMsg, Waypoint as WaypointMsg

from route_follower.route_follower_node import (
    FollowerCore, CorePose as Pose, CoreRoute as Route, CoreWaypoint as Waypoint,
    RouteFollowerNode,
)
from robot_navigator.input_watchdog_core import InputWatchdog
from robot_navigator.resume_target_gate import ResumeTargetGate
from robot_navigator.robot_navigator_node import RobotNavigator
from robot_navigator.target_guard_core import TargetGuard


def pose_message(pose):
    message = PoseMsg()
    message.position.x, message.position.y = float(pose.x), float(pose.y)
    message.orientation.z = math.sin(pose.yaw / 2)
    message.orientation.w = math.cos(pose.yaw / 2)
    return message


class OfflineStopStack:
    """通信の代わりに実callbackを呼び、最後のcmd_velだけを車体へ適用する。"""

    def __init__(self, *, distance, initial_yaw_deg, stop_yaw_deg, signal_stop, monkeypatch):
        self.seconds = 10.0
        monkeypatch.setattr(sys.modules[FollowerCore.__module__], 'time',
                            NS(time=lambda: self.seconds))
        self.dt = .05
        self.pose = Pose(1.0 - distance, 0.0, math.radians(initial_yaw_deg))
        self.commands, self.states, self.targets = [], [], []
        quiet = NS(info=lambda *a, **k: None, warn=lambda *a, **k: None)
        self.core = FollowerCore(quiet)
        self.core.update_route(Route(7, [
            Waypoint('stop', Pose(1.0, 0.0, math.radians(stop_yaw_deg)),
                     signal_stop=signal_stop, line_stop=not signal_stop),
            # 停止点yawと異なる後続点を置き、向きの選択も確認する。
            Waypoint('next', Pose(1.0, -5.0, -math.pi / 2)),
        ]))
        self.core.update_pose(self.pose)
        self.core.tick()
        assert self.core.status.name == 'RUNNING'

        clock = lambda: NS(now=lambda: Time(seconds=self.seconds))
        self.follower = NS(
            core=self.core, get_clock=clock,
            get_logger=lambda: quiet, start_immediately=True,
            pub_target=NS(publish=self.targets.append),
            pub_state=NS(publish=self.states.append), target_frame='map',
            _last_pub_target_pose=None, _last_pub_time=0.0, _last_pub_stamp=None,
            _last_pub_target_identity=None, _manual_start_stamp=TimeMsg(),
            _republish_interval=1.0, _last_state_log_time=float('inf'),
        )
        for name in ('_euclid_diff', '_pose_to_msg', '_compute_active_target_distance',
                     '_yaw_from_quat'):
            setattr(self.follower, name,
                    MethodType(getattr(RouteFollowerNode, name), self.follower))
        self.follower._copy_pose_stamped = RouteFollowerNode._copy_pose_stamped

        self.navigator = NS(
            get_clock=clock, _input_time_seconds=lambda: self.seconds,
            get_logger=lambda: quiet, cmd_pub=NS(publish=self.commands.append),
            current_pose=pose_message(self.pose), current_velocity=Twist(),
            current_goal=None, current_route_version=None,
            _target_guard=TargetGuard(), _resume_target_gate=ResumeTargetGate(),
            input_watchdog=InputWatchdog({'pose': 1.0, 'odom': 1.0}),
            _stale_inputs=(), _last_goal_stamp=None, _goal_sequence=0,
            _road_block_active=False, _follower_control_state='',
            _should_stop_due_to_road_block=lambda: False,
            publish_direction_marker=lambda *a: None, _log_fp=None,
            prev_cmd_vel=Twist(), max_v=1.0, max_w=1.0, max_a_v=.7, max_a_w=.6,
            max_decel_v=1.5, braking_delay_sec=.2, dt=self.dt,
            pos_tol=.5, ang_tol=.25,
            stop_alignment_yaw_tolerance_rad=.10,
            stop_alignment_linear_speed_tolerance_mps=.03,
            _within_goal_pos_tolerance=False, _within_goal_ang_tolerance=False,
            integral_w=0.0, integral_w_limit=1.0, prev_yaw_error=0.0,
            kp_w=.65, ki_w=.001, kd_w=.02,
            obstacle_distance=None, min_obstacle_distance=.5,
            quaternion_to_yaw=RobotNavigator.quaternion_to_yaw,
            normalize_angle=RobotNavigator.normalize_angle,
        )
        self.navigator.compute_time_optimal_cmd_vel = MethodType(
            RobotNavigator.compute_time_optimal_cmd_vel, self.navigator)
        route = RouteMsg(version=7)
        route.header.frame_id = 'map'
        route.header.stamp = TimeMsg(sec=9)
        RobotNavigator.on_active_route(self.navigator, route)

    def step(self, *, signal=None, manual=False, measured_speed=0.0):
        self.seconds += self.dt
        if signal is not None:
            self.core.update_control_inputs(sig_recog=signal)
        if manual:
            RouteFollowerNode._on_manual_start(self.follower, Bool(data=True))
        angular_speed = self.commands[-1].angular.z if self.commands else 0.0
        self.core.update_wheel_odometry(float(measured_speed), angular_speed)
        self.core.update_pose(self.pose)
        result = self.core.tick()
        RouteFollowerNode._handle_target_publish(self.follower, result)
        RouteFollowerNode._handle_state_publish(self.follower, result)
        self.navigator.current_pose = pose_message(self.pose)
        self.navigator.current_velocity = Twist()
        self.navigator.current_velocity.linear.x = float(measured_speed)
        for name in ('pose', 'odom'):
            self.navigator.input_watchdog.receive(name, self.seconds)
        RobotNavigator.on_resume_follower(self.navigator, self.states[-1])
        RobotNavigator.on_timer(self.navigator)
        command = self.commands[-1]
        self.pose = Pose(
            self.pose.x + command.linear.x * math.cos(self.pose.yaw) * self.dt,
            self.pose.y + command.linear.x * math.sin(self.pose.yaw) * self.dt,
            RobotNavigator.normalize_angle(self.pose.yaw + command.angular.z * self.dt),
        )
        return command

    def recognition_flag(self):
        return RouteFollowerNode._compute_recog_flag(self.follower)


@pytest.mark.parametrize('release', ['front_clear', 'twenty_second_deadline', 'signal_queue_sixty',
                                    'signal_queue_fixed','signal_queue_unknown','signal_queue_no_response'])
def test_classification_wait_stops_navigator_and_resumes_without_manual_start(monkeypatch, release):
    from route_follower.follower_core import AdviceDecision

    stack = OfflineStopStack(distance=2., initial_yaw_deg=0., stop_yaw_deg=0.,
                             signal_stop=False, monkeypatch=monkeypatch)
    stack.core.use_ai_advice = True
    stack.follower._voice_session = 'offline-test'
    stack.follower.pub_avoidance = NS(publish=lambda message: None)
    wp = stack.core.route.waypoints[0]
    wp.line_stop = False
    wp.left_open = wp.right_open = 2.
    wp.pose = Pose(10., 0.)
    in_queue=release.startswith('signal_queue')
    if in_queue:
        from route_follower.follower_core import Waypoint
        wp.line_stop = True
        stack.core.route.waypoints.append(Waypoint('signal',Pose(20.,0.),signal_stop=True))
    stack.core.last_target = wp.pose
    stack.navigator.obstacle_distance = .4
    for _ in range(45):
        stack.core.update_hint_stat(True, .8, .9, True)
        stack.step()
    request = stack.core.take_advice_request()
    assert request is not None
    if release!='signal_queue_no_response':
        kind='cone' if release=='signal_queue_fixed' else 'unknown' if release=='signal_queue_unknown' else 'robot'
        stack.core.submit_advice(AdviceDecision(action='avoid' if kind=='cone' else 'wait',
                                               obstacle_class=kind,confidence=.9,
                                               signal_wait_queue=release=='signal_queue_sixty'),
                                 context=request.context)
    until = stack.core._advice_stop_since + (
        5. if release=='front_clear' else 59.9 if in_queue else 19.9)
    while stack.seconds < until:
        stack.core.update_hint_stat(True, .8, .9, True)
        assert stack.step() == Twist()
        assert not stack.states[-1].target_valid
    assert stack.core.status.name == 'WAITING_OBSTACLE'
    if release in ('front_clear','signal_queue_sixty'):
        if release == 'signal_queue_sixty':
            for _ in range(8):
                stack.core.update_hint_stat(True,.8,.9,True)
                assert stack.step() == Twist()
            assert stack.core.status.name == 'WAITING_OBSTACLE'
            assert not stack.core.avoid_active
        stack.core.update_hint_stat(False, 0., 0., True)
        stack.navigator.obstacle_distance = None
        command = stack.step()
        assert stack.core.status.name == 'RUNNING'
    else:
        for _ in range(5):
            stack.core.update_hint_stat(True, .8, .9, True)
            command = stack.step()
        assert stack.core.status.name == 'AVOIDING'
    assert stack.states[-1].target_valid
    assert not stack.navigator._target_guard.recovery_required
    assert command.linear.x != 0. or command.angular.z != 0.


@pytest.mark.parametrize('distance,initial_yaw_deg,stop_yaw_deg,signal_stop', [
    pytest.param(.577255, 31.552, 2.593, True, id='E07_signal_heading'),
    pytest.param(.534, -74.0, 100.0, False, id='E06_reverse_approach'),
])
def test_recorded_stop_angles_align_without_translation_or_early_release(
    distance, initial_yaw_deg, stop_yaw_deg, signal_stop, monkeypatch,
):
    stack = OfflineStopStack(distance=distance, initial_yaw_deg=initial_yaw_deg,
                             stop_yaw_deg=stop_yaw_deg, signal_stop=signal_stop,
                             monkeypatch=monkeypatch)
    original_xy = (stack.pose.x, stack.pose.y)
    desired_yaw = math.radians(stop_yaw_deg)
    # 到達周期に青・手動入力があっても、方位合わせを飛ばさない。
    command = stack.step(signal=1, manual=True)
    assert stack.core.status.name == 'ALIGNING_STOP'
    assert stack.states[-1].target_valid
    assert command.linear.x == 0.0
    assert command.angular.z != 0.0
    assert (stack.core.last_target.x, stack.core.last_target.y) == original_xy
    assert stack.core.last_target.yaw == pytest.approx(desired_yaw)
    assert stack.recognition_flag() == 0

    for _ in range(400):
        # 方位合わせ中・完了周期の先行入力も破棄される。
        command = stack.step(signal=1, manual=True)
        assert command.linear.x == 0.0
        assert stack.core.index == 0
        assert (stack.pose.x, stack.pose.y) == original_xy
        if stack.core.status.name == 'WAITING_STOP':
            break
        assert stack.core.status.name == 'ALIGNING_STOP'
        assert stack.recognition_flag() == 0
    else:
        pytest.fail('停止点の登録方位へ20秒以内に収束しなかった')

    error = RobotNavigator.normalize_angle(desired_yaw - stack.pose.yaw)
    assert abs(error) <= stack.core.stop_alignment_yaw_tolerance_rad
    assert not stack.states[-1].target_valid
    assert command == Twist()
    assert stack.recognition_flag() == int(signal_stop)
    assert stack.navigator.current_goal is None
    assert not stack.navigator._target_guard.recovery_required
    stack.step()
    assert stack.core.status.name == 'WAITING_STOP'
    assert stack.core.index == 0

    if signal_stop:
        stack.step(signal=2)
        assert stack.core.status.name == 'WAITING_STOP'
        stack.step(signal=1)
    else:
        stack.step(signal=1)
        assert stack.core.status.name == 'WAITING_STOP'
        stack.step(manual=True)
    assert stack.core.status.name == 'RUNNING'
    assert stack.core.index == 1
    assert stack.recognition_flag() == 0


@pytest.mark.parametrize('lost_input', ['follower', 'pose', 'odom'])
def test_alignment_drops_target_and_stops_when_an_input_expires(lost_input, monkeypatch):
    stack = OfflineStopStack(distance=.577255, initial_yaw_deg=31.552,
                             stop_yaw_deg=2.593, signal_stop=True, monkeypatch=monkeypatch)
    command = stack.step()
    assert command.angular.z != 0.0
    assert stack.navigator._target_guard.valid
    stack.seconds += 1.01
    for name in ('pose', 'odom'):
        if name != lost_input:
            stack.navigator.input_watchdog.receive(name, stack.seconds)
    if lost_input != 'follower':
        result = stack.core.tick()
        RouteFollowerNode._handle_target_publish(stack.follower, result)
        RouteFollowerNode._handle_state_publish(stack.follower, result)
        RobotNavigator.on_resume_follower(stack.navigator, stack.states[-1])
    RobotNavigator.on_timer(stack.navigator)
    assert stack.commands[-1] == Twist()
    assert stack.navigator.current_goal is None
    assert stack.navigator._target_guard.recovery_required
    assert not stack.navigator._target_guard.valid
    # 受信復帰だけで旋回し直さず、明示再開を待つ。
    assert stack.step() == Twist()
    assert stack.navigator.current_goal is None
    # 復帰確認後の新しい手動開始は旋回だけを再開し、停止WPを解除しない。
    command = stack.step(manual=True)
    assert command.linear.x == 0.0 and command.angular.z < 0.0
    assert stack.core.status.name == 'ALIGNING_STOP' and stack.core.index == 0
    assert stack.navigator._target_guard.valid
    assert not stack.navigator._target_guard.recovery_required


def test_alignment_brakes_translation_before_issuing_turn_command(monkeypatch):
    stack = OfflineStopStack(distance=.577255, initial_yaw_deg=31.552,
                             stop_yaw_deg=2.593, signal_stop=True, monkeypatch=monkeypatch)
    assert stack.step(measured_speed=.4) == Twist()
    assert stack.core.status.name == 'ALIGNING_STOP'
    assert stack.step(measured_speed=.1) == Twist()
    command = stack.step(measured_speed=0.0)
    assert command.linear.x == 0.0
    assert command.angular.z < 0.0


def test_waiting_heading_change_realigns_before_accepting_a_green(monkeypatch):
    stack = OfflineStopStack(distance=.577255, initial_yaw_deg=2.593,
                             stop_yaw_deg=2.593, signal_stop=True, monkeypatch=monkeypatch)
    for _ in range(42):
        assert stack.step() == Twist()
    assert stack.core.status.name == 'WAITING_STOP'
    assert stack.recognition_flag() == 1
    stack.pose = Pose(stack.pose.x, stack.pose.y, math.radians(31.552))
    command = stack.step(signal=1)
    assert stack.core.status.name == 'ALIGNING_STOP'
    assert stack.core.index == 0
    assert stack.recognition_flag() == 0
    assert command.linear.x == 0.0 and command.angular.z < 0.0


def test_follower_and_navigator_default_yaw_tolerances_match():
    tolerances = []
    for package in ('route_follower', 'robot_navigator'):
        values = yaml.safe_load(
            (WORKSPACE / 'src' / package / 'params/default.yaml').read_text())
        tolerances.append(values[package]['ros__parameters']['stop_alignment_yaw_tolerance_rad'])
    assert tolerances[0] == tolerances[1]
    assert 0.0 < tolerances[0] < math.pi
    assert FollowerCore(NS(info=lambda *a: None)).stop_alignment_yaw_tolerance_rad == tolerances[0]
    follower = yaml.safe_load(
        (WORKSPACE / 'src/route_follower/params/default.yaml').read_text())['route_follower']['ros__parameters']
    navigator = yaml.safe_load(
        (WORKSPACE / 'src/robot_navigator/params/default.yaml').read_text())['robot_navigator']['ros__parameters']
    assert follower['stop_alignment_linear_speed_tolerance_mps'] == navigator['stop_alignment_linear_speed_tolerance_mps']
    core = FollowerCore(NS(info=lambda *a: None))
    for name in ('stop_alignment_linear_speed_tolerance_mps',
                 'stop_alignment_angular_speed_tolerance_rps', 'stop_alignment_stop_hold_sec'):
        assert getattr(core, name) == follower[name]


def test_already_aligned_approach_cannot_release_while_braking(monkeypatch):
    stack = OfflineStopStack(distance=.577255, initial_yaw_deg=2.593,
                             stop_yaw_deg=2.593, signal_stop=True, monkeypatch=monkeypatch)
    for _ in range(50):
        assert stack.step(signal=1, manual=True, measured_speed=.4) == Twist()
        assert stack.core.status.name == 'ALIGNING_STOP' and stack.core.index == 0
        assert stack.recognition_flag() == 0
    for _ in range(40):
        assert stack.step(signal=1, manual=True) == Twist()
        assert stack.core.status.name == 'ALIGNING_STOP' and stack.core.index == 0
    for _ in range(3):
        assert stack.step(signal=1, manual=True) == Twist()
        if stack.core.status.name == 'WAITING_STOP':
            break
    assert stack.core.status.name == 'WAITING_STOP'
    stack.step()
    assert stack.core.status.name == 'WAITING_STOP' and stack.core.index == 0
    stack.step(signal=1)
    assert stack.core.status.name == 'RUNNING' and stack.core.index == 1


@pytest.mark.parametrize('manual_first', [False, True])
def test_route_callbacks_cannot_manufacture_manual_start_after_a_stop(monkeypatch, manual_first):
    stack = OfflineStopStack(distance=.577255, initial_yaw_deg=2.593,
                             stop_yaw_deg=2.593, signal_stop=True, monkeypatch=monkeypatch)
    for _ in range(42):
        stack.step()
    assert stack.core.status.name == 'WAITING_STOP'
    target = WaypointMsg(label='stop', signal_stop=True)
    target.pose = pose_message(Pose(5., 4., math.radians(2.593)))
    for version, requires_manual in ((8, manual_first), (9, False), (10, False)):
        message = RouteMsg(version=version, waypoints=[target],
                           require_manual_start=requires_manual)
        RouteFollowerNode._on_route(stack.follower, message)
        assert stack.core.tick().state['status'] == 'IDLE'
        assert stack.core._get_control_snapshot()[0] is None
        RouteFollowerNode._on_sig_recog(stack.follower, NS(data=1))
        assert stack.core.tick().state['status'] == 'IDLE'
    RouteFollowerNode._on_manual_start(stack.follower, Bool(data=True))
    assert stack.core.tick().state['status'] == 'RUNNING'
    assert stack.core.route_version == 10


@pytest.mark.parametrize('invalid', ['position_nan', 'zero_quaternion', 'nonunit_quaternion'])
def test_invalid_pose_callback_blocks_stop_progress_and_target_until_normal_pose(monkeypatch, invalid):
    stack = OfflineStopStack(distance=.577255, initial_yaw_deg=2.593,
                             stop_yaw_deg=2.593, signal_stop=True, monkeypatch=monkeypatch)
    for _ in range(42):
        stack.step()
    assert stack.core.status.name == 'WAITING_STOP'
    message = PoseWithCovarianceStamped()
    message.pose.pose = pose_message(stack.pose)
    if invalid == 'position_nan':
        message.pose.pose.position.x = float('nan')
    elif invalid == 'zero_quaternion':
        message.pose.pose.orientation.z = message.pose.pose.orientation.w = 0.
    else:
        message.pose.pose.orientation.w = 2.
    RouteFollowerNode._on_pose(stack.follower, message)
    RouteFollowerNode._on_sig_recog(stack.follower, NS(data=1))
    RouteFollowerNode._on_manual_start(stack.follower, Bool(data=True))
    for _ in range(3):
        result = stack.core.tick()
        RouteFollowerNode._handle_target_publish(stack.follower, result)
        RouteFollowerNode._handle_state_publish(stack.follower, result)
        assert result.target_pose is None
        assert not stack.states[-1].target_valid
        assert stack.core.status.name == 'ALIGNING_STOP' and stack.core.index == 0
    message.pose.pose = pose_message(stack.pose)
    RouteFollowerNode._on_pose(stack.follower, message)
    assert stack.core.tick().state['status'] == 'WAITING_STOP'
    assert stack.core.tick().state['status'] == 'WAITING_STOP'
    assert stack.core.index == 0
    RouteFollowerNode._on_sig_recog(stack.follower, NS(data=1))
    assert stack.core.tick().state['status'] == 'RUNNING' and stack.core.index == 1
