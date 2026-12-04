from pathlib import Path
from types import SimpleNamespace as NS
import sys
import pytest
sys.path.insert(0, str(Path(__file__).parents[1] / 'route_manager'))
from manager_core import RouteManagerCore, RouteModel, VersionMM, WaypointLite, Pose2D, FollowerStateUpdate
from resume_guard import ResumeGuard


@pytest.fixture
def core():
    c = RouteManagerCore(lambda *a: None, lambda *a: None, lambda *a: None, lambda *a: None)
    c.route_model = RouteModel([WaypointLite(label='a', pose=Pose2D(0, 0)),
                               WaypointLite(label='stop', pose=Pose2D(4, 0), line_stop=True)], VersionMM(1))
    yield c
    c.loop.call_soon_threadsafe(c.loop.stop)
    c._loop_thread.join(2)
    c.loop.close()


def test_select_preserves_route_and_rejects_late_progress(core):
    original = core.route_model
    result = core.run_async(core.select_start(100, 1, lambda *a: '')).result(2)
    assert result.success
    assert core.route_model.current_index == 1
    assert core.route_model.require_manual_start
    assert core.route_model.waypoints == original.waypoints
    assert core.fsm.state == core.fsm.S_ACTIVE
    old = FollowerStateUpdate(route_version=100, state='FINISHED', active_waypoint_index=0)
    assert not core.run_async(core.on_follower_state_update(old)).result(2).success
    assert core.current_index == 1
    assert core.current_status == 'idle'


def test_selected_stop_alignment_marks_route_as_started(core):
    result = core.run_async(core.select_start(100, 1, lambda *a: '')).result(2)
    assert result.success and core.current_status == 'idle'
    update = FollowerStateUpdate(route_version=101, state='ALIGNING_STOP',
                                 active_waypoint_index=1, active_waypoint_label='stop')
    assert core.run_async(core.on_follower_state_update(update)).result(2).success
    assert core.current_status == 'running'
    assert core.route_model.current_index == 1


@pytest.mark.parametrize('version,index,reason', [(99, 1, ''), (100, -1, ''), (100, 2, ''), (100, 0, 'moving')])
def test_reject_without_mutation(core, version, index, reason):
    original = core.route_model
    assert not core.run_async(core.select_start(version, index, lambda *a: reason)).result(2).success
    assert core.route_model is original


def samples(guard, moving=0., frame='map', pending=False):
    header = NS(frame_id=frame, stamp=NS(sec=10, nanosec=0))
    guard.drive(NS(header=header, mode=2, output_linear_x=moving, output_angular_z=0., auto_resume_pending=pending))
    guard.odom(NS(header=header, twist=NS(twist=NS(linear=NS(x=moving, y=0.), angular=NS(z=0.)))))
    guard.pose(NS(header=header, pose=NS(pose=NS(position=NS(x=0., y=0.)))))
    guard.follower(NS(header=header, route_version=100))


def test_guard_accepts_motion_and_checks_age_frame_distance_and_pose(core):
    now = [0.]
    guard = ResumeGuard(clock=lambda: now[0], ros_clock=lambda: 10.)
    assert guard.check(core.route_model, 1)
    samples(guard)
    assert guard.check(core.route_model, 1) == ''
    now[0] = .6
    samples(guard)
    assert guard.check(core.route_model, 1) == ''
    samples(guard, moving=.1)
    assert guard.check(core.route_model, 1) == ''
    samples(guard)
    now[0] = 1.2
    samples(guard, frame='odom')
    assert '座標系' in guard.check(core.route_model, 1)
    samples(guard, pending=True)
    assert '復帰待ち' in guard.check(core.route_model, 1)
    samples(guard)
    core.route_model.waypoints[1].pose.x = 101
    assert '100 m' in guard.check(core.route_model, 1)
    now[0] = 3
    assert '未受信' in guard.check(core.route_model, 1)
