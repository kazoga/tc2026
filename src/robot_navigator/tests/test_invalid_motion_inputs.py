"""不正入力の停止と明示復旧をcallbackで検証する。Node/DDSは起動しない。"""

import math

import pytest
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry

from robot_navigator.robot_navigator_node import RobotNavigator
from test_stop_alignment_control import pose, timer_controller


def pose_message():
    message = PoseWithCovarianceStamped()
    message.pose.pose = pose()
    return message


@pytest.mark.parametrize('component', ['position.x', 'position.y', 'position.z',
                                      'orientation.x', 'orientation.y',
                                      'orientation.z', 'orientation.w'])
@pytest.mark.parametrize('invalid', [math.nan, math.inf, -math.inf])
def test_nonfinite_pose_immediately_stops_alignment_and_revokes_input(component, invalid):
    node = timer_controller()
    message = pose_message()
    group, field = component.split('.')
    setattr(getattr(message.pose.pose, group), field, invalid)
    RobotNavigator.on_pose_enu(node, message)
    assert node.current_pose is None
    assert node.current_goal is None
    assert node.commands[-1] == Twist()
    assert node._target_guard.recovery_required
    assert not node._target_guard.valid
    assert 'pose' in node.input_watchdog.stale_inputs(node.now)
    RobotNavigator.on_timer(node)
    assert node.commands[-1] == Twist()


@pytest.mark.parametrize('quaternion', [(0., 0., 0., 0.), (0., 0., 0., 2.),
                                      (0., 0., .5, 1.), (1e308, 0., 0., 1.)])
def test_nonunit_quaternion_is_rejected(quaternion):
    node = timer_controller()
    message = pose_message()
    q = message.pose.pose.orientation
    q.x, q.y, q.z, q.w = quaternion
    RobotNavigator.on_pose_enu(node, message)
    assert node.commands[-1] == Twist()
    assert node.current_pose is None
    assert node._target_guard.recovery_required


@pytest.mark.parametrize('component', ['linear.x', 'linear.y', 'linear.z',
                                      'angular.x', 'angular.y', 'angular.z'])
@pytest.mark.parametrize('invalid', [math.nan, math.inf, -math.inf])
def test_nonfinite_odometry_immediately_stops_alignment(component, invalid):
    node = timer_controller()
    message = Odometry()
    group, field = component.split('.')
    setattr(getattr(message.twist.twist, group), field, invalid)
    RobotNavigator.on_odom(node, message)
    assert node.current_velocity is None
    assert node.current_goal is None
    assert node.commands[-1] == Twist()
    assert node._target_guard.recovery_required
    assert 'odom' in node.input_watchdog.stale_inputs(node.now)


@pytest.mark.parametrize('name', ['pose', 'odom'])
def test_valid_input_recovery_requires_new_manual_acknowledgement(name):
    node = timer_controller()
    if name == 'pose':
        message = pose_message()
        message.pose.pose.orientation.z = math.nan
        RobotNavigator.on_pose_enu(node, message)
        RobotNavigator.on_pose_enu(node, pose_message())
    else:
        message = Odometry()
        message.twist.twist.angular.z = math.nan
        RobotNavigator.on_odom(node, message)
        RobotNavigator.on_odom(node, Odometry())
    assert node.input_watchdog.stale_inputs(node.now) == ()
    guard = node._target_guard
    assert not guard.receive(
        version=1, state='ALIGNING_STOP', issued=100.01, now=100.01, ros_now=100.01,
        target_valid=True, target_stamp=99.5)
    assert guard.reason == 'manual_resume_required'
    assert node.current_goal is None
    assert guard.receive(
        version=1, state='ALIGNING_STOP', issued=100.03, now=100.03, ros_now=100.03,
        target_valid=True, target_stamp=100.02, manual_start_stamp=100.02)
    assert guard.valid and not guard.recovery_required


def test_invalid_pose_before_initial_authorization_waits_for_valid_input():
    node = timer_controller()
    node._target_guard.ever_authorized = False
    node._target_guard.valid = False
    message = PoseWithCovarianceStamped()
    message.pose.pose.orientation.w = 0.0
    RobotNavigator.on_pose_enu(node, message)
    assert node.commands[-1] == Twist()
    assert not node._target_guard.recovery_required
    RobotNavigator.on_pose_enu(node, pose_message())
    assert node.current_pose is not None
    assert node.input_watchdog.stale_inputs(node.now) == ()
