"""走行中の開始点変更と受信鮮度・距離の境界をROS非依存で確認する。"""

from types import SimpleNamespace as NS

import pytest

from route_manager.resume_guard import ResumeGuard


def route_at(distance):
    return NS(
        version=NS(to_int=lambda: 100), frame_id='map',
        waypoints=[NS(has_pose_enu=True, pose=NS(x=distance, y=0.))],
    )


def receive(guard, *, linear=0., angular=0., lateral=0., stamp=0.):
    header = NS(frame_id='map', stamp=NS(sec=stamp, nanosec=0))
    guard.drive(NS(header=header, mode=2, output_linear_x=linear,
                   output_angular_z=angular, auto_resume_pending=False))
    guard.odom(NS(header=header, twist=NS(twist=NS(
        linear=NS(x=linear, y=lateral), angular=NS(z=angular)))))
    guard.pose(NS(header=header, pose=NS(pose=NS(position=NS(x=0., y=0.)))))
    guard.follower(NS(header=header, route_version=100))


def fresh_guard(**kwargs):
    now = [0.]
    guard = ResumeGuard(clock=lambda: now[0], **kwargs)
    receive(guard)
    now[0] = .5
    receive(guard)
    return guard, now


@pytest.mark.parametrize('duration', [0., .1, .5])
def test_selection_does_not_require_stationary_dwell(duration):
    now = [0.]
    guard = ResumeGuard(clock=lambda: now[0])
    now[0] = duration
    receive(guard, linear=.4, angular=.3)
    assert guard.check(route_at(4.), 0) == ''


@pytest.mark.parametrize('axis', ['linear', 'angular', 'lateral'])
@pytest.mark.parametrize('speed,allowed', [
    (.03, True), (-.03, True), (.030001, True), (-.030001, True), (.5, True), (-.5, True),
    (float('nan'), False), (float('inf'), False),
])
def test_moving_wheels_are_allowed_and_nonfinite_values_are_rejected(axis, speed, allowed):
    guard, now = fresh_guard()
    receive(guard, **{axis: speed})
    assert (guard.check(route_at(4.), 0) == '') == allowed


@pytest.mark.parametrize('age,allowed', [(1., True), (1.000001, False)])
def test_receive_timeout_includes_the_boundary(age, allowed):
    guard, now = fresh_guard()
    now[0] += age
    assert (guard.check(route_at(4.), 0) == '') == allowed


@pytest.mark.parametrize('age,allowed', [
    (-.2, True), (-.200001, False), (1., True), (1.000001, False),
    (float('nan'), False),
])
def test_measurement_age_has_separate_past_and_future_limits(age, allowed):
    guard, _ = fresh_guard(ros_clock=lambda: age)
    assert (guard.check(route_at(4.), 0) == '') == allowed


@pytest.mark.parametrize('distance,allowed', [
    (30., True), (31., True), (50., True), (100., True), (100.000001, False),
    (float('nan'), False), (float('inf'), False),
])
def test_distance_is_inclusive_and_requires_a_finite_position(distance, allowed):
    guard, _ = fresh_guard()
    assert (guard.check(route_at(distance), 0) == '') == allowed


def test_fresh_samples_after_input_gap_allow_immediate_selection():
    guard, now = fresh_guard()
    now[0] += 1.000001
    assert '未受信' in guard.check(route_at(4.), 0)
    receive(guard, linear=.3)
    assert guard.check(route_at(4.), 0) == ''


@pytest.mark.parametrize('mode', [1, 2])
def test_both_autonomous_and_manual_modes_allow_moving_selection(mode):
    guard, _ = fresh_guard()
    receive(guard, linear=.5, angular=.4)
    header = NS(frame_id='map', stamp=NS(sec=0, nanosec=0))
    guard.drive(NS(header=header, mode=mode, output_linear_x=.7,
                   output_angular_z=-.3, auto_resume_pending=False))
    assert guard.check(route_at(4.), 0) == ''
