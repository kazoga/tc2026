"""Selected SHIFT reporting follows route acceptance and the robot's heading."""
from pathlib import Path
import math
import sys
from types import SimpleNamespace
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]/'route_manager'))
from manager_core import RouteManagerCore, RouteModel, VersionMM, WaypointLite, Pose2D, FollowerStateUpdate


@pytest.fixture
def core():
    core = RouteManagerCore(lambda *a: None, lambda *a: None, lambda *a: None, lambda *a: None)
    yield core
    core.loop.call_soon_threadsafe(core.loop.stop)
    core._loop_thread.join(timeout=2.)
    core.loop.close()


@pytest.mark.parametrize('yaw,side', [(0., 'right'), (math.pi, 'left')])
@pytest.mark.parametrize('follower_state', ['RUNNING', 'ALIGNING_STOP'])
def test_shift_reports_robot_relative_selected_distance_only_after_acceptance(core, yaw, side, follower_state):
    previous = WaypointLite(label='1', index=0, pose=Pose2D(x=0., y=0.))
    target = WaypointLite(label='2', index=1, pose=Pose2D(x=5., y=0.), right_open=.7, left_open=.5)
    core.route_model = RouteModel([previous, target], VersionMM(major=1), current_index=1)
    pose = Pose2D(x=2., y=0., orientation_z=math.sin(yaw/2), orientation_w=math.cos(yaw/2))
    assert core._try_shift(previous, target, 1, SimpleNamespace(current_pose=pose))
    assert core.avoidance_plan['side'] == side
    assert core.avoidance_plan['distance'] == pytest.approx(.7)
    assert core.avoidance_plan['phase'] == 'selected'
    def follower(version, index):
        core.run_async(core.on_follower_state_update(FollowerStateUpdate(
            route_version=version, state=follower_state, active_waypoint_index=index))).result(timeout=2.)
    follower(100, 1)
    assert core.avoidance_plan['phase'] == 'selected'
    follower(101, 1)
    assert core.avoidance_plan['phase'] == 'active'
    follower(101, 2)
    assert core.avoidance_plan['phase'] == 'completed'
    core._accept_route(core.route_model, log_prefix='test', source='planner')
    assert core.avoidance_plan['phase'] == 'cancelled'
