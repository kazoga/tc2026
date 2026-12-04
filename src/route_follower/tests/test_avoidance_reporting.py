import math
import pytest
from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint


@pytest.mark.parametrize('left,right,side,offset', [(.8, .5, 'right', .5), (.4, .9, 'left', .4)])
def test_report_selected_plan_matches_subgoal_in_robot_frame(left, right, side, offset):
    core = FollowerCore()
    wp = Waypoint('12', Pose(8., 5.), left_open=1., right_open=1.)
    core.update_route(Route(101, [wp]))
    core.update_pose(Pose(2., 3., math.pi/2))
    core.tick()
    assert core._start_avoidance_sequence(wp, core.current_pose, left, right)
    state = core._make_state_dict()
    assert state['avoid_selected_side'] == side
    assert state['avoid_selected_offset_m'] == pytest.approx(offset)
    assert state['avoid_plan_version'] == 101
    assert state['avoid_plan_index'] == 0
    first = core.avoid_subgoals[0][1]
    lateral = -(first.x-core.current_pose.x)
    assert lateral == pytest.approx(offset if side == 'left' else -offset)
    identity = state['avoid_plan_sequence']
    core.status = FollowerStatus.AVOIDING
    for _ in range(2):
        core.update_pose(core.avoid_subgoals[0][1])
        state = core.tick().state
    assert state['avoid_phase'] == 'completed'
    assert state['avoid_plan_sequence'] == identity
    core.update_route(Route(102, [wp]))
    assert core.tick().state['avoid_phase'] == 'cancelled'


def test_failed_avoidance_is_cancelled_not_completed():
    core = FollowerCore()
    wp = Waypoint('1', Pose(10., 0.), left_open=1.)
    core.update_route(Route(1, [wp])); core.update_pose(Pose(0., 0.)); core.tick()
    core._start_avoidance_sequence(wp, core.current_pose, .5, 0.)
    core._enter_waiting_reroute()
    core.notify_reroute_failed('failed')
    assert core._make_state_dict()['avoid_phase'] == 'cancelled'
    assert core.status == FollowerStatus.WAITING_OBSTACLE
