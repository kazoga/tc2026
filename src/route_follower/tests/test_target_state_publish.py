"""ROSノードを起動せず、送信メッセージの状態・目標の対応を確認する。"""

from types import MethodType, SimpleNamespace as NS

import pytest
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
from std_msgs.msg import Bool

from route_follower.route_follower_node import RouteFollowerNode
from route_follower.follower_core import FollowerOutput, FollowerStatus, Pose


def publisher():
    clock = NS(seconds=10.0)
    targets, states, controls = [], [], []
    node = NS(
        get_clock=lambda: NS(now=lambda: Time(seconds=clock.seconds)),
        core=NS(route_version=7, index=2, last_target=None,
                get_current_pose=lambda: None,
                get_current_waypoint_label=lambda: 'goal',
                update_control_inputs=lambda **values: controls.append(values)),
        pub_target=NS(publish=targets.append),
        pub_state=NS(publish=states.append),
        target_frame='map',
        _last_pub_target_pose=None,
        _last_pub_time=0.0,
        _last_pub_stamp=None,
        _last_pub_target_identity=None,
        _manual_start_stamp=TimeMsg(),
        _republish_interval=1.0,
        _last_state_log_time=float('inf'),
    )
    for name in ('_euclid_diff', '_pose_to_msg', '_compute_active_target_distance'):
        setattr(node, name, MethodType(getattr(RouteFollowerNode, name), node))
    return node, clock, targets, states, controls


def output(status='RUNNING', pose=Pose(4.0, 2.0, 0.5), version=7):
    return FollowerOutput(pose, {
        'route_version': version,
        'status': status,
        'active_waypoint_index': 2,
        'active_waypoint_label': 'goal',
        'avoid_count': 0,
        'reason': '',
    })


def publish(node, result):
    RouteFollowerNode._handle_target_publish(node, result)
    RouteFollowerNode._handle_state_publish(node, result)


@pytest.mark.parametrize('status', ['RUNNING', 'AVOIDING', 'ALIGNING_STOP'])
def test_heartbeat_contains_corresponding_target_with_stable_directive_stamp(status):
    node, clock, targets, states, _ = publisher()
    result = output(status)
    publish(node, result)
    first = states[-1]
    assert first.target_valid
    assert first.route_version == 7 and first.state == status
    assert first.target == targets[-1]
    assert first.target.header.frame_id == 'map'
    assert first.target.pose.position.x == 4.0
    assert first.target.pose.orientation.w != 0.0
    assert first.manual_start_stamp == TimeMsg()

    clock.seconds = 10.05
    publish(node, result)
    assert len(targets) == 1  # active_targetはまだ再送間隔内。
    assert states[-1].target_valid and states[-1].target == first.target
    assert states[-1].header.stamp != first.header.stamp

    clock.seconds = 11.1
    publish(node, result)
    assert len(targets) == 2
    assert targets[-1] == first.target
    assert states[-1].target == targets[-1]
    assert states[-1].header.stamp != states[-1].target.header.stamp


@pytest.mark.parametrize('status', [
    state.name for state in FollowerStatus
    if state not in (FollowerStatus.RUNNING, FollowerStatus.AVOIDING, FollowerStatus.ALIGNING_STOP)
] + ['UNKNOWN'])
def test_nonmoving_state_never_authorizes_retained_target(status):
    node, clock, targets, states, _ = publisher()
    publish(node, output())
    clock.seconds = 10.05
    publish(node, output(status))
    assert len(targets) == 1
    assert states[-1].state == status
    assert not states[-1].target_valid
    assert states[-1].target == PoseStamped()


@pytest.mark.parametrize('status', ['IDLE', 'RUNNING', 'AVOIDING', 'ALIGNING_STOP', 'ERROR'])
def test_missing_target_is_invalid_even_when_state_allows_motion(status):
    node, _, targets, states, _ = publisher()
    publish(node, output(status, pose=None))
    assert targets == []
    assert not states[-1].target_valid
    assert states[-1].target == PoseStamped()


def test_unlimited_internal_attempt_count_cannot_overflow_state_message():
    node, _, _, states, _ = publisher()
    result = output()
    result.state['avoid_count'] = 1 << 50
    publish(node, result)
    assert states[-1].avoidance_attempt_count == (1 << 31) - 1


def test_recognition_and_deadline_are_published_with_current_state_and_route():
    node, _, _, states, _ = publisher()
    result = output('WAITING_OBSTACLE')
    result.state.update(obstacle_class='person', obstacle_confidence=.9,
                        obstacle_rationale='歩行者を確認', obstacle_phase='waiting',
                        obstacle_wait_remaining_sec=13.2, obstacle_stop_elapsed_sec=6.8,
                        obstacle_signal_queue=False)
    publish(node, result)
    message = states[-1]
    assert message.route_version == 7 and message.state == 'WAITING_OBSTACLE'
    assert message.obstacle_class == 'person' and message.obstacle_rationale == '歩行者を確認'
    assert message.obstacle_wait_remaining_sec == pytest.approx(13.2)
    assert not message.target_valid


def test_manual_start_reissues_same_target_with_new_directive_stamp():
    node, clock, targets, states, controls = publisher()
    publish(node, output())
    original = states[-1].target
    clock.seconds = 10.05
    RouteFollowerNode._on_manual_start(node, Bool(data=True))
    publish(node, output())
    assert controls == [{'manual_start': True}]
    assert len(targets) == 2
    assert states[-1].target == targets[-1]
    assert states[-1].target.pose == original.pose
    assert states[-1].target.header.stamp != original.header.stamp
    assert states[-1].manual_start_stamp == states[-1].target.header.stamp
    started = states[-1].manual_start_stamp

    clock.seconds = 10.1
    RouteFollowerNode._on_manual_start(node, Bool(data=False))
    publish(node, output())
    assert controls[-1] == {'manual_start': False}
    assert len(targets) == 2
    assert states[-1].target.header.stamp == targets[-1].header.stamp
    assert states[-1].manual_start_stamp == started


@pytest.mark.parametrize('status', ['IDLE', 'WAITING_STOP', 'ERROR', 'FINISHED'])
def test_manual_start_ack_does_not_authorize_a_nonmoving_state(status):
    node, _, targets, states, controls = publisher()
    RouteFollowerNode._on_manual_start(node, Bool(data=True))
    publish(node, output(status, pose=None))
    assert controls == [{'manual_start': True}]
    assert states[-1].manual_start_stamp == TimeMsg(sec=10)
    assert targets == []
    assert not states[-1].target_valid


def test_new_route_generation_reissues_target_even_at_same_coordinates():
    node, clock, targets, states, _ = publisher()
    publish(node, output())
    original = states[-1].target
    clock.seconds = 10.05
    publish(node, output(version=8))
    assert len(targets) == 2
    assert states[-1].route_version == 8
    assert states[-1].target == targets[-1]
    assert states[-1].target.pose == original.pose
    assert states[-1].target.header.stamp != original.header.stamp


def test_heading_only_target_change_reissues_directive():
    node, clock, targets, states, _ = publisher()
    publish(node, output())
    original = states[-1].target
    clock.seconds = 10.05
    publish(node, output('ALIGNING_STOP', pose=Pose(4.0, 2.0, -0.25)))
    assert len(targets) == 2
    assert states[-1].target_valid
    assert states[-1].target.header.stamp != original.header.stamp
    assert states[-1].target.pose.orientation != original.pose.orientation


def test_manual_start_during_alignment_can_acknowledge_watchdog_recovery():
    node, _, targets, states, controls = publisher()
    node.core.status = FollowerStatus.ALIGNING_STOP
    RouteFollowerNode._on_manual_start(node, Bool(data=True))
    publish(node, output('ALIGNING_STOP'))
    assert controls == [{'manual_start': True}]
    assert states[-1].manual_start_stamp == TimeMsg(sec=10)
    assert states[-1].target_valid
    assert targets[-1] == states[-1].target
