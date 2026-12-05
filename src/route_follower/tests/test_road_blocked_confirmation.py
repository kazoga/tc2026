"""道路封鎖はTrueへの遷移から確認し、再受信で期限を延期しない。"""
from types import SimpleNamespace as NS

import pytest

from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint
from test_obstacle_retry import Scenario, start_classified_avoidance


@pytest.fixture
def blocked_clock(monkeypatch):
    clock = NS(now=100.)
    monkeypatch.setattr('route_follower.follower_core.time.time', lambda: clock.now)
    return clock, FollowerCore(NS(info=lambda *_: None))


@pytest.mark.parametrize('repeat', [False, True])
def test_confirmation_starts_with_first_true(blocked_clock, repeat):
    clock, core = blocked_clock
    core.update_control_inputs(road_blocked=True)
    for offset in (1., 2., 3., 4.9):
        clock.now = 100. + offset
        if repeat:
            core.update_control_inputs(road_blocked=True)
        assert not core._is_road_blocked_sustained()
    clock.now = 105.
    if repeat:
        core.update_control_inputs(road_blocked=True)
    assert core._is_road_blocked_sustained()


def test_false_cancels_short_true_and_retrue_starts_new_confirmation(blocked_clock):
    clock, core = blocked_clock
    core.update_control_inputs(road_blocked=True)
    clock.now = 104.9
    core.update_control_inputs(road_blocked=False)
    clock.now = 110.
    assert not core._is_road_blocked_sustained()
    core.update_control_inputs(road_blocked=True)
    clock.now = 114.9
    core.update_control_inputs(road_blocked=True)
    assert not core._is_road_blocked_sustained()
    clock.now = 115.
    assert core._is_road_blocked_sustained()
    core.update_control_inputs(road_blocked=False)
    assert not core._is_road_blocked_sustained()


def test_route_replacement_discards_held_confirmation(blocked_clock):
    clock, core = blocked_clock
    core.update_route(Route(1, [Waypoint('first', Pose(10., 0.))]))
    core.tick()
    core.update_control_inputs(road_blocked=True)
    clock.now = 105.
    assert core._is_road_blocked_sustained()
    core.update_route(Route(2, [Waypoint('second', Pose(12., 0.))]))
    core.tick()
    assert not core._is_road_blocked_sustained()
    assert core._get_control_snapshot()[2] is None
    clock.now = 110.
    core.update_control_inputs(road_blocked=True)
    clock.now = 114.9
    assert not core._is_road_blocked_sustained()
    clock.now = 115.
    assert core._is_road_blocked_sustained()


def test_other_control_inputs_do_not_clear_blocked_confirmation(blocked_clock):
    clock, core = blocked_clock
    core.update_control_inputs(road_blocked=True)
    clock.now = 103.
    core.update_control_inputs(manual_start=True, sig_recog=1)
    core._consume_control_inputs()
    clock.now = 105.
    assert core._is_road_blocked_sustained()


def test_repeated_blocked_reports_allow_reroute_during_local_restop(monkeypatch):
    scene = Scenario(monkeypatch)
    start_classified_avoidance(scene)
    scene.advance(.5, speed=.2)
    for _ in range(49):
        scene.core.update_control_inputs(road_blocked=True)
        scene.advance(.1)
    assert scene.core.status == FollowerStatus.AVOIDING
    assert not scene.core._obstacle_retry_pending
    for _ in range(3):
        scene.core.update_control_inputs(road_blocked=True)
        scene.advance(.1)
    assert scene.core.status == FollowerStatus.WAITING_REROUTE
    assert scene.core.last_stagnation_reason == 'road_blocked'
    assert scene.core.reroute_request_context is not None
    assert not scene.core._obstacle_retry_pending
