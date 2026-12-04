"""未解除の停止点をL字回避で通り過ぎないことを幾何で検証する。"""

import math
from types import SimpleNamespace

import pytest

from route_follower.follower_core import (
    AdviceDecision, FollowerCore, Pose, Route, Waypoint,
)


def transformed(pose, yaw):
    return Pose(math.cos(yaw) * pose.x - math.sin(yaw) * pose.y,
                math.sin(yaw) * pose.x + math.cos(yaw) * pose.y,
                pose.yaw + yaw)


def setup_stop(distance=1.0, yaw=0.0, current_stop=True, signal=True):
    core = FollowerCore(SimpleNamespace(info=lambda *_: None))
    previous = Waypoint('previous', transformed(Pose(-2.0, 0.0), yaw))
    stop = Waypoint('stop', transformed(Pose(distance, 0.0), yaw),
                    signal_stop=signal, line_stop=not signal, left_open=1.0, right_open=1.0)
    waypoints = [previous, stop]
    if not current_stop:
        waypoints.insert(1, Waypoint('current', transformed(Pose(0.2, 0.0), yaw),
                                     left_open=1.0, right_open=1.0))
    core.update_route(Route(1, waypoints, start_index=1))
    core.update_pose(transformed(Pose(0.0, 0.0), yaw))
    core.tick()
    return core


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2.0, math.pi, -math.pi / 2.0, 0.37])
@pytest.mark.parametrize('current_stop', [True, False])
@pytest.mark.parametrize('signal', [True, False])
@pytest.mark.parametrize('hints', [(0.6, 0.8), (1.2, 1.3)])
def test_current_or_upcoming_stop_cannot_be_crossed_at_any_heading(yaw, current_stop, signal, hints):
    core = setup_stop(yaw=yaw, current_stop=current_stop, signal=signal)
    assert not core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, *hints)
    assert not core.avoid_active
    assert not core.avoid_subgoals
    assert core.avoid_plan_sequence == 0


def test_ai_advice_cannot_bypass_stop_boundary():
    core = setup_stop()
    advice = AdviceDecision(action='avoid', side='R', offset_m=0.4, request_id='test')
    assert not core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose,
                                              0.6, 0.8, advice)


@pytest.mark.parametrize('hints', [(0.6, 0.8), (1.2, 1.3)])
def test_safe_avoidance_before_farther_stop_is_allowed(hints):
    core = setup_stop(distance=3.0)
    assert core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, *hints)
    assert all(pose.x < 3.0 for _, pose in core.avoid_subgoals)


def test_turn_uses_incoming_route_tangent_instead_of_stop_gaze_yaw():
    core = FollowerCore(SimpleNamespace(info=lambda *_: None))
    # 停止点は北向き区間にあり、停止時だけ東を見る。
    route = [Waypoint('previous', Pose(0.0, -2.0)),
             Waypoint('current', Pose(0.0, 0.0), left_open=1.0, right_open=1.0),
             Waypoint('stop', Pose(0.0, 1.0, 0.0), signal_stop=True)]
    core.update_route(Route(1, route, start_index=1))
    core.update_pose(Pose(0.0, 0.0, math.pi / 2.0))
    core.tick()
    assert not core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, 0.6, 0.8)


def test_stop_barrier_checks_intermediate_subgoal_even_if_final_is_before_it():
    core = setup_stop()
    assert core._avoidance_crosses_pending_stop(
        core.get_current_waypoint(), Pose(0.0, 0.0), (Pose(1.2, 0.5), Pose(0.8, 1.0)))


def test_stop_guard_falls_back_to_other_feasible_side():
    core = setup_stop(distance=0.8)
    core.current_pose = Pose(0.0, 0.0, math.pi / 2.0)
    # 北向き走行の右回避だけが東側の停止境界を越える。
    assert core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, 1.0, 0.9)
    assert core.avoid_selected_side == 'left'


def test_first_route_stop_uses_registered_heading_when_no_incoming_segment_exists():
    core = FollowerCore(SimpleNamespace(info=lambda *_: None))
    stop = Waypoint('stop', Pose(0.0, 1.0, math.pi / 2.0), line_stop=True, left_open=1.0)
    core.update_route(Route(1, [stop]))
    core.update_pose(Pose(0.0, 0.0, math.pi / 2.0))
    core.tick()
    assert not core._start_avoidance_sequence(stop, core.current_pose, 1.0, 0.0)


def test_e06_recorded_left_avoidance_would_cross_stop_and_is_rejected():
    core = FollowerCore(SimpleNamespace(info=lambda *_: None))
    stop = Waypoint('E06', Pose(263.25735721666166, 185.17430070051688,
                               math.radians(100.071975187127)), line_stop=True,
                    left_open=0.8, right_open=0.6)
    pose = Pose(263.06475314665386, 184.48928206302125, math.radians(69.90293360678578))
    previous = Waypoint('WP1089', Pose(262.3438847442227, 182.2128707006883))
    core.update_route(Route(107, [previous, stop], start_index=1))
    core.update_pose(pose)
    core.tick()
    assert not core._start_avoidance_sequence(stop, pose, 0.8, 0.0)
