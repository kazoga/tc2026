from types import SimpleNamespace as NS
from geometry_msgs.msg import Pose, PoseStamped, Twist
from tc_route_msgs.msg import Route, FollowerState
from robot_navigator.robot_navigator_node import RobotNavigator
from robot_navigator.resume_target_gate import ResumeTargetGate


def test_prepared_route_clears_old_goal_until_new_version_is_started():
    outputs = []
    node = NS(current_goal=Pose(), current_route_version=100, _road_block_active=False,
              _last_goal_stamp=None, _goal_sequence=0, integral_w=1., prev_yaw_error=1.,
              _resume_target_gate=ResumeTargetGate(),
              cmd_pub=NS(publish=outputs.append))
    route = Route(version=101, require_manual_start=True)
    route.header.stamp.sec = 10
    RobotNavigator.on_active_route(node, route)
    assert node.current_goal is None and outputs[-1] == Twist()
    target = PoseStamped()
    target.header.stamp.sec = 11
    target.pose.position.x = 4.
    RobotNavigator.on_goal(node, target)
    assert node.current_goal is None
    RobotNavigator.on_resume_follower(node, FollowerState(route_version=100, state='RUNNING'))
    RobotNavigator.on_goal(node, target)
    assert node.current_goal is None
    RobotNavigator.on_resume_follower(node, FollowerState(route_version=101, state='RUNNING'))
    target.header.stamp.sec = 9
    RobotNavigator.on_goal(node, target)
    assert node.current_goal is None
    target.header.stamp.sec = 11
    RobotNavigator.on_goal(node, target)
    assert node.current_goal.position.x == 4.
    assert node._resume_target_gate.pending_version is None
