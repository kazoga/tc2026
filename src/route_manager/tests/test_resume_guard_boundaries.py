"""開始点の受理閾値と停止継続の境界をROS非依存で確認する。"""

from types import SimpleNamespace as NS

import pytest

from route_manager.resume_guard import ResumeGuard, ResumePolicy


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


def stationary_guard(**kwargs):
    now = [0.]
    guard = ResumeGuard(clock=lambda: now[0], **kwargs)
    receive(guard)
    now[0] = .5
    receive(guard)
    return guard, now


@pytest.mark.parametrize('duration,allowed', [(.499999, False), (.5, True)])
def test_stationary_duration_includes_the_boundary(duration, allowed):
    now = [0.]
    guard = ResumeGuard(clock=lambda: now[0])
    receive(guard)
    now[0] = duration
    receive(guard)
    assert (guard.check(route_at(4.), 0) == '') == allowed


@pytest.mark.parametrize('axis', ['linear', 'angular', 'lateral'])
@pytest.mark.parametrize('speed,allowed', [
    (.03, True), (-.03, True), (.030001, False), (-.030001, False),
    (float('nan'), False), (float('inf'), False),
])
def test_speed_thresholds_and_nonfinite_values(axis, speed, allowed):
    guard, now = stationary_guard()
    receive(guard, **{axis: speed})
    assert (guard.check(route_at(4.), 0) == '') == allowed


@pytest.mark.parametrize('age,allowed', [(1., True), (1.000001, False)])
def test_receive_timeout_includes_the_boundary(age, allowed):
    guard, now = stationary_guard()
    now[0] += age
    assert (guard.check(route_at(4.), 0) == '') == allowed


@pytest.mark.parametrize('age,allowed', [
    (-.2, True), (-.200001, False), (1., True), (1.000001, False),
    (float('nan'), False),
])
def test_measurement_age_has_separate_past_and_future_limits(age, allowed):
    guard, _ = stationary_guard(ros_clock=lambda: age)
    assert (guard.check(route_at(4.), 0) == '') == allowed


@pytest.mark.parametrize('distance,allowed', [
    (30., True), (30.000001, False), (float('nan'), False), (float('inf'), False),
])
def test_distance_is_inclusive_and_requires_a_finite_position(distance, allowed):
    guard, _ = stationary_guard()
    assert (guard.check(route_at(distance), 0) == '') == allowed


def test_input_gap_restarts_stationary_dwell():
    guard, now = stationary_guard()
    now[0] += 1.000001
    receive(guard)
    assert '停止' in guard.check(route_at(4.), 0)
    now[0] += .5
    receive(guard)
    assert guard.check(route_at(4.), 0) == ''


def test_linear_and_angular_thresholds_are_independent():
    policy = ResumePolicy(linear_stop_threshold_mps=.01, angular_stop_threshold_radps=.02)
    guard, _ = stationary_guard(policy=policy)
    receive(guard, linear=.01, angular=.02)
    assert guard.check(route_at(4.), 0) == ''
    receive(guard, angular=.020001)
    assert '停止' in guard.check(route_at(4.), 0)
