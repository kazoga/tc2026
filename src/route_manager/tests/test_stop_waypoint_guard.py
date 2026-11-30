"""停止点の再計画・SHIFT・SKIP禁止をROSを起動せず検証する。"""

from copy import deepcopy
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'route_manager'))
from manager_core import (Pose2D, RouteManagerCore, RouteModel, StuckReason,
                          StuckReport, VersionMM, WaypointLite)


@pytest.fixture
def core():
    routes, statuses, route_states, planner_calls = [], [], [], []
    value = RouteManagerCore(
        lambda *_: None, routes.append, lambda *args: statuses.append(args),
        lambda *args: route_states.append(args))
    value.route_model = RouteModel([
        WaypointLite(label='previous', index=0, pose=Pose2D(0., 0.)),
        WaypointLite(label='E07', index=1, pose=Pose2D(5., 0.),
                     right_open=.8, left_open=1., not_skip=False),
        WaypointLite(label='next', index=2, pose=Pose2D(10., 0.)),
    ], VersionMM(1, 3), current_index=1, current_label='E07')
    value.current_index, value.current_label = 1, 'E07'
    value.fsm._state = value.fsm.S_ACTIVE
    value.test_routes, value.test_statuses = routes, statuses
    value.test_route_states, value.test_planner_calls = route_states, planner_calls

    async def update(*args):
        planner_calls.append(args)
        return NS(success=False, message='no replacement route')

    value._planner_update = update
    yield value
    value.loop.call_soon_threadsafe(value.loop.stop)
    value._loop_thread.join(2.)
    value.loop.close()


def report(reason):
    return StuckReport(
        route_version=103, current_index=1, current_label='E07',
        current_pose=Pose2D(4.5, 0.), reason_code=int(reason), reason_detail='',
        avoid_trial_count=2, last_hint_blocked=True, last_applied_offset_m=.8)


def mark_stop(core, flags, fixed=False):
    waypoint = core.route_model.waypoints[1]
    waypoint.line_stop, waypoint.signal_stop = flags
    waypoint.segment_is_fixed = fixed
    core._update_current_segment_flag()


@pytest.mark.parametrize('flags', [(True, False), (False, True), (True, True)])
@pytest.mark.parametrize('fixed', [False, True])
@pytest.mark.parametrize('reason', list(StuckReason))
def test_stuck_stop_is_held_without_replanning_or_reissuing(core, flags, fixed, reason):
    mark_stop(core, flags, fixed)
    original = deepcopy(core.route_model)
    result = core.run_async(core.on_report_stuck(report(reason))).result(2.)
    assert not result.success and result.message == 'stop_waypoint_blocked'
    assert core.route_model == original
    assert core.test_routes == core.test_planner_calls == []
    assert core.current_status == 'holding'
    assert core.test_statuses[-1] == ('holding', 'failed', 'stop_waypoint_blocked', 103)
    assert core.test_route_states[-1][-1] == 'stop_waypoint_blocked'
    assert core._last_replan_offset_hint == 0.
    assert core._shift_preference == {} and core._skip_history == {}


@pytest.mark.parametrize('flags', [(True, False), (False, True), (True, True)])
@pytest.mark.parametrize('entry', ['shift', 'skip'])
def test_direct_local_adjustment_cannot_change_or_skip_stop(core, flags, entry):
    mark_stop(core, flags)
    original = deepcopy(core.route_model)
    previous, target = core.route_model.waypoints[:2]
    assert not target.not_skip
    if entry == 'shift':
        assert not core._try_shift(previous, target, 1, report(StuckReason.FRONT_BLOCKED))
    else:
        assert not core._try_skip(1)
    assert core.route_model == original and core.test_routes == []
    assert core._shift_preference == {} and core._skip_history == {}
    assert core._skip_allowed


def test_missing_report_at_stop_is_held_without_route_mutation(core):
    mark_stop(core, (False, True), fixed=True)
    original = deepcopy(core.route_model)
    result = core.run_async(core._cb_replan(None)).result(2.)
    assert not result.success and result.message == 'stop_waypoint_blocked'
    assert core.route_model == original and core.test_routes == []
    assert core.test_planner_calls == []


@pytest.mark.parametrize('with_report', [False, True])
def test_nonstop_replan_still_attempts_planner_then_shift(core, with_report):
    result = core.run_async(core._cb_replan(
        report(StuckReason.FRONT_BLOCKED) if with_report else None)).result(2.)
    assert result.success and result.message == 'shift'
    assert len(core.test_planner_calls) == len(core.test_routes) == 1
    assert core.route_model.version.to_int() == 104
    assert core.route_model.waypoints[1].pose.y != 0.


def test_nonstop_without_open_space_can_still_skip(core):
    core.route_model.waypoints[1].right_open = 0.
    core.route_model.waypoints[1].left_open = 0.
    result = core.run_async(core._cb_replan(report(StuckReason.FRONT_BLOCKED))).result(2.)
    assert result.success and result.message == 'skipped'
    assert core.route_model.current_index == 2
    assert core.route_model.version.to_int() == 104
    assert len(core.test_routes) == 1


def test_road_blocked_nonstop_fixed_segment_can_still_reissue(core):
    core.route_model.waypoints[1].segment_is_fixed = True
    core._update_current_segment_flag()
    original_waypoints = deepcopy(core.route_model.waypoints)
    result = core.run_async(core._cb_replan(report(StuckReason.ROAD_BLOCKED))).result(2.)
    assert result.success and result.message == 'road_blocked_fixed'
    assert core.route_model.version.to_int() == 104
    assert core.route_model.waypoints == original_waypoints
    assert len(core.test_routes) == 1 and core.test_planner_calls == []
