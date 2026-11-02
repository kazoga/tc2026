"""許容幅を超える回避を生成せず、成立しない閉塞では再計画待ちを維持する。"""
import math

import pytest

from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint


def prepared_core(left=1., right=1.):
    core = FollowerCore()
    waypoint = Waypoint('1', Pose(10., 0.), left_open=left, right_open=right)
    core.update_route(Route(1, [waypoint]))
    core.update_pose(Pose(2., 3., .7))
    core.tick()
    return core, waypoint


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('source', ['waypoint', 'hint'])
@pytest.mark.parametrize('invalid', [0., -.1, .1, math.nextafter(.35, 0.),
                                    float('nan'), float('inf'), -float('inf')])
def test_unavailable_or_too_small_side_never_gets_minimum_width(side, source, invalid):
    widths = {'left': 0., 'right': 0.}
    hints = {'left': 0., 'right': 0.}
    widths[side] = invalid if source == 'waypoint' else 1.
    hints[side] = invalid if source == 'hint' else 1.
    core, waypoint = prepared_core(**widths)
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, hints['left'], hints['right'])
    assert not core.avoid_subgoals
    assert not core.avoid_active
    assert core.avoid_plan_sequence == 0


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('waypoint_limit,hint_limit,global_limit,expected', [
    (.6, .8, 5., .6), (1., .5, 5., .5), (2., 3., .7, .7), (.35, .35, .35, .35),
])
def test_lateral_component_respects_each_limit(side, waypoint_limit, hint_limit, global_limit, expected):
    widths = {'left': 0., 'right': 0.}
    hints = {'left': 0., 'right': 0.}
    widths[side], hints[side] = waypoint_limit, hint_limit
    core, waypoint = prepared_core(**widths)
    core.avoid_max_offset_m = global_limit
    origin = core.current_pose
    assert core._start_avoidance_sequence(waypoint, origin, hints['left'], hints['right'])
    assert core.avoid_selected_side == side
    assert core.avoid_selected_offset_m == expected
    assert core.avoid_selected_offset_m <= min(waypoint_limit, hint_limit, global_limit)
    sign = 1. if side == 'left' else -1.
    for _, goal in core.avoid_subgoals:
        lateral = -math.sin(origin.yaw)*(goal.x-origin.x) + math.cos(origin.yaw)*(goal.y-origin.y)
        assert lateral == pytest.approx(sign*expected)


@pytest.mark.parametrize('left,right,hint_left,hint_right,side,offset', [
    (.1, .8, 1., .5, 'right', .5),
    (.8, .1, .5, 1., 'left', .5),
    (float('nan'), .8, 1., .5, 'right', .5),
    (.8, float('inf'), .5, 1., 'left', .5),
    (.8, .8, float('nan'), .5, 'right', .5),
    (.8, .8, .5, float('inf'), 'left', .5),
    (.8, .8, .6, .5, 'right', .5),
    (.8, .8, .5, .5, 'left', .5),
])
def test_selects_only_feasible_side_with_smaller_offset(left, right, hint_left, hint_right, side, offset):
    core, waypoint = prepared_core(left, right)
    assert core._start_avoidance_sequence(waypoint, core.current_pose, hint_left, hint_right)
    assert core.avoid_selected_side == side
    assert core.avoid_selected_offset_m == offset


@pytest.mark.parametrize('left,right', [(0., 0.), (.1, .2), (-1., -1.),
                                       (float('nan'), float('inf'))])
def test_blocked_without_a_feasible_side_remains_waiting_for_reroute(monkeypatch, left, right):
    core, _ = prepared_core(left, right)
    core.stagnation_grace_until = 0.
    monkeypatch.setattr(core, '_check_stagnation_tick', lambda **_: True)
    core.update_hint_stat(True, 1., 1., True)
    output = core.tick()
    assert output.state['status'] == 'WAITING_REROUTE'
    assert core.last_stagnation_reason == 'no_space'
    assert not core.avoid_active and not core.avoid_subgoals
    assert core.avoid_plan_sequence == 0
    # 開始入力だけで再計画待ちから抜けず、新しい回避計画も作らない。
    core.update_control_inputs(manual_start=True)
    assert core.tick().state['status'] == 'WAITING_REROUTE'
    assert core.avoid_plan_sequence == 0


def test_unblocked_hint_does_not_create_an_avoidance_or_force_rerouting(monkeypatch):
    core, _ = prepared_core(0., 0.)
    core.stagnation_grace_until = 0.
    monkeypatch.setattr(core, '_check_stagnation_tick', lambda **_: True)
    core.update_hint_stat(False, 0., 0., True)
    assert core.tick().state['status'] == FollowerStatus.RUNNING.name
    assert not core.avoid_active


@pytest.mark.parametrize('parameter', ['avoid_min_offset_m', 'avoid_max_offset_m',
                                     'avoid_forward_clearance_m', 'avoid_back_offset_m'])
@pytest.mark.parametrize('invalid', [-1., float('nan'), float('inf'), -float('inf')])
def test_invalid_geometry_settings_cannot_create_a_plan(parameter, invalid):
    core, waypoint = prepared_core()
    setattr(core, parameter, invalid)
    with pytest.raises(ValueError, match=parameter):
        core.validate_avoidance_parameters()
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)
    assert not core.avoid_subgoals


def test_minimum_cannot_exceed_maximum_and_zero_width_disables_avoidance():
    core, waypoint = prepared_core()
    core.avoid_max_offset_m = .1
    with pytest.raises(ValueError, match='avoid_min_offset_m'):
        core.validate_avoidance_parameters()
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)
    core.avoid_min_offset_m = core.avoid_max_offset_m = 0.
    core.validate_avoidance_parameters()
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)


def test_zero_forward_clearance_is_rejected_but_zero_back_offset_is_valid():
    core, waypoint = prepared_core()
    core.avoid_forward_clearance_m = 0.
    with pytest.raises(ValueError, match='avoid_forward_clearance_m'):
        core.validate_avoidance_parameters()
    core.avoid_forward_clearance_m = 2.
    core.avoid_back_offset_m = 0.
    core.validate_avoidance_parameters()
    assert core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)
