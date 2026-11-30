"""停止点では位置到達と方位完了を分離し、新しい解除入力だけを受理する。"""

import math
from types import SimpleNamespace

import pytest

from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint


def approaching_stop(signal=True, yaw=0.0, pose=None, clock=None):
    core = FollowerCore(SimpleNamespace(info=lambda *_: None))
    stop = Waypoint('stop', Pose(1.0, 0.0, yaw, 0.4, 0.3, 0.2, 0.1),
                    line_stop=not signal, signal_stop=signal)
    core.update_route(Route(1, [stop, Waypoint('next', Pose(3.0, 1.0, -1.0))]))
    core.update_pose(pose or Pose(0.45, 0.0, 0.5))
    core.tick()
    if clock is not None:
        clock.settle(core)
    return core, stop


@pytest.mark.parametrize('signal', [True, False])
def test_position_arrival_aligns_at_fixed_xy_using_registered_heading(signal, stop_clock):
    core, stop = approaching_stop(signal, clock=stop_clock)
    out = core.tick()
    assert core.status is FollowerStatus.ALIGNING_STOP
    assert core.index == 0
    target = out.target_pose
    assert (target.x, target.y) == (0.45, 0.0)
    assert target.yaw == stop.pose.yaw
    assert (target.orientation_x, target.orientation_y,
            target.orientation_z, target.orientation_w) == (0.0, 0.0, 0.0, 1.0)
    assert target is not stop.pose

    core.update_pose(Pose(0.50, 0.02, 0.2))
    assert core.tick().target_pose is target
    assert core.status is FollowerStatus.ALIGNING_STOP
    core.update_pose(Pose(0.52, 0.03, 0.08))
    assert core.tick().target_pose is target
    assert core.status is FollowerStatus.WAITING_STOP


@pytest.mark.parametrize('signal,input_name', [(True, 'sig_recog'), (True, 'manual_start'),
                                            (False, 'manual_start')])
def test_inputs_before_or_during_alignment_do_not_release_stop(signal, input_name, stop_clock):
    core, _ = approaching_stop(signal, clock=stop_clock)
    value = 1 if input_name == 'sig_recog' else True
    core.update_control_inputs(**{input_name: value})
    assert core.tick().state['status'] == 'ALIGNING_STOP'
    core.update_control_inputs(**{input_name: value})
    core.update_pose(Pose(0.45, 0.0, 0.0))
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.index == 0
    core.update_control_inputs(**{input_name: value})
    assert core.tick().state['status'] == 'RUNNING'
    assert core.index == 1
    assert core._stop_alignment_target is None


def test_heading_wraparound_and_already_aligned_arrival(stop_clock):
    core, _ = approaching_stop(yaw=math.pi - 0.04, pose=Pose(0.45, 0.0, -math.pi + 0.04),
                               clock=stop_clock)
    assert core.tick().state['status'] == 'WAITING_STOP'


def test_waiting_heading_hysteresis_and_strict_release_recheck(stop_clock):
    core, _ = approaching_stop(pose=Pose(0.45, 0.0, 0.0), clock=stop_clock)
    core.tick()
    for yaw in (0.101, 0.099, 0.12, 0.14):
        core.update_pose(Pose(0.45, 0.0, yaw))
        assert core.tick().state['status'] == 'WAITING_STOP'
    core.update_control_inputs(sig_recog=1)
    assert core.tick().state['status'] == 'ALIGNING_STOP'
    core.update_pose(Pose(0.45, 0.0, 0.0))
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.index == 0


def test_waiting_heading_drift_realigns_at_new_xy_without_automatic_release(stop_clock):
    core, _ = approaching_stop(pose=Pose(0.45, 0.0, 0.0), clock=stop_clock)
    core.tick()
    core.update_pose(Pose(0.48, 0.02, 0.16))
    out = core.tick()
    assert out.state['status'] == 'ALIGNING_STOP'
    assert (out.target_pose.x, out.target_pose.y) == (0.48, 0.02)


@pytest.mark.parametrize('require_manual_start', [True, False])
def test_new_route_discards_alignment_anchor_and_old_release_input(require_manual_start):
    core, _ = approaching_stop()
    core.tick()
    old_target = core.last_target
    core.update_control_inputs(manual_start=True, sig_recog=1)
    replacement = Waypoint('replacement', Pose(10.0, 20.0, 1.0))
    core.update_route(Route(2, [replacement], require_manual_start=require_manual_start))
    out = core.tick()
    assert core._stop_alignment_target is None
    assert core.last_target is not old_target
    assert core.index == 0
    assert out.state['status'] == 'IDLE'
    assert core._get_control_snapshot()[:2] == (None, None)
    assert core.tick().state['status'] == 'IDLE'
    core.update_control_inputs(manual_start=True)
    assert core.tick().state['status'] == 'RUNNING'
    assert core.last_target is replacement.pose


@pytest.mark.parametrize('initial_yaw', [0.0, 0.5])
def test_same_stop_yaw_update_realigns_at_current_xy(initial_yaw, stop_clock):
    core, _ = approaching_stop(pose=Pose(0.45, 0.0, initial_yaw), clock=stop_clock)
    core.tick()
    core.update_control_inputs(manual_start=True, sig_recog=1)
    same_stop = Waypoint('stop', Pose(1.0, 0.0, -0.5), signal_stop=True)
    core.update_route(Route(2, [same_stop, Waypoint('next', Pose(9.0, 4.0))]))
    out = core.tick()
    assert out.state['status'] == 'ALIGNING_STOP'
    assert (out.target_pose.x, out.target_pose.y) == (0.45, 0.0)
    assert out.target_pose.yaw == -0.5
    assert core._get_control_snapshot()[:2] == (None, None)


@pytest.mark.parametrize('change', ['position', 'stop_type', 'remove_stop'])
def test_changed_stop_geometry_or_attributes_require_new_start(stop_clock, change):
    core, _ = approaching_stop(pose=Pose(.45, 0., 0.), clock=stop_clock)
    assert core.tick().state['status'] == 'WAITING_STOP'
    replacement = Waypoint('stop', Pose(5., 4., 0.) if change == 'position' else Pose(1., 0., 0.),
                           line_stop=change == 'stop_type', signal_stop=change == 'position')
    core.update_control_inputs(sig_recog=1, manual_start=True)
    core.update_route(Route(2, [replacement, Waypoint('next', Pose(9., 4.))]))
    assert core.tick().state['status'] == 'IDLE'
    assert core._route_start_requires_manual
    core.update_route(Route(3, [replacement]))
    core.update_control_inputs(sig_recog=1)
    assert core.tick().state['status'] == 'IDLE'
    core.update_control_inputs(manual_start=True)
    assert core.tick().state['status'] == 'RUNNING'


def test_stop_route_requiring_manual_start_keeps_hold_across_later_automatic_route(stop_clock):
    core, stop = approaching_stop(pose=Pose(.45, 0., 0.), clock=stop_clock)
    assert core.tick().state['status'] == 'WAITING_STOP'
    core.update_route(Route(2, [stop], require_manual_start=True))
    assert core.tick().state['status'] == 'IDLE'
    core.update_route(Route(3, [stop], require_manual_start=False))
    assert core.tick().state['status'] == 'IDLE'
    core.update_control_inputs(manual_start=True)
    assert core.tick().state['status'] == 'RUNNING'


def test_replacing_stop_with_another_stop_requires_new_manual_start():
    core, _ = approaching_stop()
    core.tick()
    other_stop = Waypoint('other-stop', Pose(10.0, 20.0, 1.0), signal_stop=True)
    core.update_route(Route(2, [other_stop]))
    assert core.tick().state['status'] == 'IDLE'
    assert core.start_immediately
    # 続けて別の経路が配信されても明示開始の必須条件を消さない。
    core.update_route(Route(3, [other_stop]))
    assert core.tick().state['status'] == 'IDLE'
    core.update_control_inputs(manual_start=True)
    assert core.tick().state['status'] == 'RUNNING'


@pytest.mark.parametrize('invalid', [0.0, -0.1, math.pi, float('nan'), float('inf')])
def test_invalid_alignment_tolerance_rejected(invalid):
    core = FollowerCore()
    core.stop_alignment_yaw_tolerance_rad = invalid
    with pytest.raises(ValueError, match='stop_alignment_yaw_tolerance_rad'):
        core.validate_stop_alignment_parameters()


def test_nonfinite_stop_heading_cannot_authorize_motion():
    core, _ = approaching_stop(yaw=float('nan'))
    out = core.tick()
    assert out.state['status'] == 'ERROR'
    assert out.target_pose is None


@pytest.mark.parametrize('speed,angular', [(.8, 0.), (.04, 0.), (.03, 0.),
                                          (0., .04), (0., .03)])
def test_aligned_heading_does_not_accept_green_until_wheels_stop_for_two_seconds(
    stop_clock, speed, angular,
):
    core, _ = approaching_stop(pose=Pose(.45, 0., 0.))
    for step in range(22):
        stop_clock.now = 100. + step * .1
        core.update_wheel_odometry(speed, angular)
        core.update_control_inputs(sig_recog=1, manual_start=True)
        assert core.tick().state['status'] == 'ALIGNING_STOP'
        assert core.index == 0
    if speed < .05 and angular < .10:
        assert core._is_currently_stopped()  # 滞留用の低速窓とは別に判定する。
    started = stop_clock.now
    for step in range(20):
        stop_clock.now = started + step * .1
        core.update_wheel_odometry(0., 0.)
        core.update_control_inputs(sig_recog=1)
        assert core.tick().state['status'] == 'ALIGNING_STOP'
    stop_clock.now = started + 2.
    core.update_wheel_odometry(0., 0.)
    core.update_control_inputs(sig_recog=1)
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.index == 0
    core.update_control_inputs(sig_recog=1)
    assert core.tick().state['status'] == 'RUNNING'
    assert core.index == 1


@pytest.mark.parametrize('loss', ['gap', 'linear', 'angular', 'nan'])
def test_waiting_stop_discards_release_when_wheel_stop_confirmation_is_lost(stop_clock, loss):
    core, _ = approaching_stop(pose=Pose(.45, 0., 0.), clock=stop_clock)
    assert core.tick().state['status'] == 'WAITING_STOP'
    if loss == 'gap':
        stop_clock.now += core.wheel_odom_timeout_sec + .001
    else:
        core.update_wheel_odometry(
            float('nan') if loss == 'nan' else (.03 if loss == 'linear' else 0.),
            .03 if loss == 'angular' else 0.)
    core.update_control_inputs(sig_recog=1, manual_start=True)
    assert core.tick().state['status'] == 'ALIGNING_STOP'
    assert core.index == 0
    stop_clock.settle(core)
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.tick().state['status'] == 'WAITING_STOP'
    assert core.index == 0


@pytest.mark.parametrize('name', ['stop_alignment_linear_speed_tolerance_mps',
                                 'stop_alignment_angular_speed_tolerance_rps',
                                 'stop_alignment_stop_hold_sec'])
@pytest.mark.parametrize('invalid', [0., -.1, float('nan'), float('inf')])
def test_invalid_wheel_stop_parameters_are_rejected(name, invalid):
    core = FollowerCore()
    setattr(core, name, invalid)
    with pytest.raises(ValueError, match=name):
        core.validate_stop_alignment_parameters()
