import pytest
from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint


@pytest.mark.parametrize('state', list(FollowerStatus))
def test_select_start_resets_every_state_and_discards_old_start(state, stop_clock):
    core = FollowerCore()
    core.status = state
    core.start_immediately = True
    core.update_control_inputs(manual_start=True, sig_recog=1)
    core.update_pose(Pose(0, 0))
    core.update_route(Route(102, [Waypoint('a', Pose(2, 0)), Waypoint('stop', Pose(4, 0), line_stop=True)],
                            start_index=1, require_manual_start=True))
    result = core.tick()
    assert result.target_pose is None
    assert core.status == FollowerStatus.IDLE
    assert core.index == 1
    assert core.tick().target_pose is None
    core.update_control_inputs(manual_start=True)
    assert core.tick().target_pose == Pose(4, 0)
    core.update_pose(Pose(4, 0))
    stop_clock.settle(core)
    core.tick()
    assert core.status == FollowerStatus.WAITING_STOP
    assert core.index == 1  # 選択点の停止属性を飛ばさない
