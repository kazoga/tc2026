"""助言の待機・遅延応答・幅制限を、確定した経路と観測値に対して検証する。"""

import math
import time

import pytest

from route_follower.follower_core import AdviceDecision, FollowerCore, Pose, Route, Waypoint


def blocked_core(monkeypatch):
    core = FollowerCore()
    core.use_ai_advice = True
    waypoints = [Waypoint(str(i), Pose(float(10 + i), 0.), left_open=1., right_open=1.)
                 for i in range(2)]
    core.update_route(Route(1, waypoints))
    core.update_pose(Pose(0., 0.))
    core.tick()
    core.update_hint_stat(True, 1., 1., True)
    core.stagnation_grace_until = 0.
    core._advice_stop_since = time.time() - core.advice_trigger_hold_sec - 1.
    monkeypatch.setattr(core, '_is_currently_stopped', lambda: True)
    monkeypatch.setattr(core, '_check_stagnation_tick', lambda **kwargs: True)
    return core


@pytest.mark.parametrize('decision,expected', [
    (AdviceDecision(action='avoid', side='L', offset_m=.5, obstacle_class='cone', confidence=.9), 'AVOIDING'),
    (AdviceDecision(action='wait', wait_sec=1.), 'WAITING_OBSTACLE'),
    (None, 'WAITING_OBSTACLE'),
])
def test_pending_advice_is_reconsidered_after_a_result(monkeypatch, decision, expected):
    core = blocked_core(monkeypatch)
    request = core.take_advice_request()
    assert core.tick().state['status'] == 'STAGNATION_DETECTED'
    assert core.submit_advice(decision, 'unavailable' if decision is None else '', request.context)
    assert core.tick().state['status'] == expected


def test_pending_advice_times_out_without_a_callback(monkeypatch):
    core = blocked_core(monkeypatch)
    request = core.take_advice_request()
    assert core.tick().state['status'] == 'STAGNATION_DETECTED'
    core._advice_request_time -= core.advice_wait_limit_sec + 1.
    assert core.tick().state['status'] == 'WAITING_OBSTACLE'
    assert core.advice_request_context is None
    assert not core.submit_advice(AdviceDecision(action='wait', wait_sec=20.), '', request.context)


@pytest.mark.parametrize('elapsed', [10., 10.01, 17.65])
def test_expired_classification_window_does_not_issue_zero_timeout_requests(monkeypatch, elapsed):
    core = blocked_core(monkeypatch)
    monkeypatch.setattr('route_follower.follower_core.time.time', lambda: 100.)
    core._advice_stop_since = 100. - elapsed
    core.status = type(core.status).STAGNATION_DETECTED
    for _ in range(20):
        request = core.take_advice_request()
        if request:
            core.submit_advice(None, 'server_unavailable', request.context)
        assert request is None
    assert core._advice_call_total == 0


@pytest.mark.parametrize('change', ['route', 'waypoint', 'clear'])
def test_delayed_advice_cannot_follow_a_changed_situation(monkeypatch, change):
    core = blocked_core(monkeypatch)
    request = core.take_advice_request()
    if change == 'route':
        core.update_route(Route(2, [Waypoint('new', Pose(20., 0.), left_open=1.)]))
    elif change == 'waypoint':
        core.update_pose(Pose(10., 0.))
    else:
        core.update_hint_stat(False, 1., 1., True)
    core.tick()
    assert core.advice_request_context is None
    assert not core.submit_advice(AdviceDecision(action='avoid', side='L', offset_m=.5),
                                  '', request.context)
    assert core._advice_result is None


@pytest.mark.parametrize('source', ['layer', 'waypoint'])
@pytest.mark.parametrize('width', [0., -.1, .1, math.nextafter(.35, 0.), math.nan, math.inf])
@pytest.mark.parametrize('advice', [None, AdviceDecision(action='avoid', side='L', offset_m=1.)])
def test_every_width_limit_applies_to_ai_and_normal_avoidance(source, width, advice):
    core = FollowerCore()
    wp = Waypoint('narrow', Pose(10., 0.), left_open=width if source == 'waypoint' else 1.)
    if source == 'layer':
        core.update_layer_clearance(width, 0.)
    assert not core._start_avoidance_sequence(wp, Pose(0., 0.), .1, 0., advice)
    assert not core.avoid_subgoals


@pytest.mark.parametrize('required', [0., -.1, math.nan, math.inf])
@pytest.mark.parametrize('advice', [None, AdviceDecision(action='avoid', side='L', offset_m=1.)])
def test_missing_required_shift_blocks_ai_and_normal_avoidance(required, advice):
    """必要量が得られない側は、助言があっても回避しない."""
    core = FollowerCore()
    wp = Waypoint('narrow', Pose(10., 0.), left_open=1.)
    assert not core._start_avoidance_sequence(wp, Pose(0., 0.), required, 0., advice)
    assert not core.avoid_subgoals


def test_advice_for_a_side_beyond_its_limit_uses_the_truncated_fallback():
    """必要量が上限を超える側の助言は採用せず、切り詰めた回避の選択に従う."""
    core = FollowerCore()
    wp = Waypoint('narrow', Pose(10., 0.), left_open=1.)
    assert core._start_avoidance_sequence(
        wp, Pose(0., 0.), 1.2, 0., AdviceDecision(action='avoid', side='L', offset_m=.5))
    assert core.avoid_selected_side == 'left'
    assert core.avoid_selected_offset_m == 1.


@pytest.mark.parametrize('advised,expected', [(.9, .5), (.1, .4), (.45, .45)])
def test_ai_offset_stays_between_required_shift_and_layer_limit(advised, expected):
    """助言の横移動量は、必要量以上かつ実測空き幅以下へ収める."""
    core = FollowerCore()
    core.update_layer_clearance(.5, 0.)
    wp = Waypoint('narrow', Pose(10., 0.), left_open=1.)
    assert core._start_avoidance_sequence(
        wp, Pose(0., 0.), .4, 0., AdviceDecision(action='avoid', side='L', offset_m=advised))
    assert core.avoid_selected_offset_m == expected


def test_new_route_leaves_the_old_obstacle_wait(monkeypatch):
    core = blocked_core(monkeypatch)
    core._enter_waiting_obstacle(AdviceDecision(action='wait', wait_sec=20.))
    core.update_route(Route(2, [Waypoint('new', Pose(20., 0.), left_open=1.)]))
    assert core.tick().state['status'] in ('RUNNING', 'STAGNATION_DETECTED')
    assert core.obstacle_wait_until is None
