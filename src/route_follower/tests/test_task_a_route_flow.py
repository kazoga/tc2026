"""本番のA経路を使い、停止・往復・出口復帰の追従順序をROS通信なしで確認する。"""

from pathlib import Path
import sys
from types import MethodType, SimpleNamespace as NS

import pytest

WORKSPACE = Path(__file__).resolve().parents[3]
for package in ('route_follower', 'route_planner', 'geo_pose_converter'):
    sys.path.insert(0, str(WORKSPACE / 'src' / package))

from geo_pose_converter.geo_core import load_projection_config_from_yaml
from route_follower import route_follower_node as follower
from route_planner.route_builder import RouteBuilder


@pytest.fixture(params=['tsukuba2026', 'tsukuba2026_5m'])
def task_a_route(request):
    directory = WORKSPACE / 'src/route_planner/routes' / request.param
    projection = load_projection_config_from_yaml(str(
        WORKSPACE / 'src/route_planner/routes/tsukuba2026_5m/projection.yaml'))
    builder = RouteBuilder(str(directory / 'route_config_task_a.yaml'),
                           csv_base_dir=str(directory), projection=projection)
    builder.load()
    return builder.build_route('', '', []).waypoints


def receive_route(node, waypoints, index, version=100):
    follower.RouteFollowerNode._on_route(node, NS(
        version=version, waypoints=waypoints, start_index=index,
        start_waypoint_label=waypoints[index].label, require_manual_start=True,
    ))
    node.core.tick()


def make_node(waypoints, index):
    node = NS(core=follower.FollowerCore(NS(info=lambda *args: None)), start_immediately=False)
    node._yaw_from_quat = MethodType(follower.RouteFollowerNode._yaw_from_quat, node)
    receive_route(node, waypoints, index)
    return node


def test_e04_manual_stop_then_a_return_continues_to_fixed_part2(task_a_route, stop_clock):
    labels = [wp.label for wp in task_a_route]
    entry_stop = labels.index('E04')
    gates = [i for i, label in enumerate(labels) if label == 'G']
    exit_index = labels.index('WP0739')
    assert len(gates) == 2
    assert entry_stop < gates[0] < labels.index('O11') < gates[1] < exit_index
    node = make_node(task_a_route, entry_stop)
    core = node.core
    core.update_control_inputs(manual_start=True)
    core.tick()
    core.update_pose(core.get_current_waypoint().pose)
    stop_clock.settle(core)
    core.tick()
    assert core.status == follower.FollowerStatus.WAITING_STOP
    assert core.index == entry_stop
    core.update_control_inputs(sig_recog=1)
    for _ in range(3):
        core.tick()
        assert core.status == follower.FollowerStatus.WAITING_STOP
        assert core.index == entry_stop

    core.update_control_inputs(manual_start=True)
    core.tick()
    visited = []
    for _ in range(len(task_a_route)):
        assert core.status == follower.FollowerStatus.RUNNING
        visited.append(core.index)
        if core.index == exit_index + 1:
            break
        assert core.index <= exit_index
        core.update_pose(core.get_current_waypoint().pose)
        core.tick()
    else:
        pytest.fail('Aから固定経路後半へ復帰しませんでした')

    assert visited == list(range(entry_stop + 1, exit_index + 2))
    assert [labels[i] for i in visited if labels[i] in ('G', 'O2', 'O11')] == [
        'G', 'O2', 'O11', 'O2', 'G']
    assert task_a_route[exit_index].segment_is_fixed
    assert task_a_route[exit_index + 1].segment_is_fixed
    assert [wp.label for wp in task_a_route if wp.signal_stop] == ['E07', 'E11']


@pytest.mark.parametrize('previous_state', [follower.FollowerStatus.ERROR,
                                           follower.FollowerStatus.AVOIDING])
def test_exit_recovery_discards_old_start_and_never_targets_a_again(
    task_a_route, previous_state,
):
    labels = [wp.label for wp in task_a_route]
    node = make_node(task_a_route, labels.index('O11'))
    core = node.core
    core.status = previous_state
    core.update_control_inputs(manual_start=True, sig_recog=1)
    exit_index = labels.index('WP0739')
    receive_route(node, task_a_route, exit_index, version=101)
    for _ in range(3):
        assert core.tick().target_pose is None
        assert core.status == follower.FollowerStatus.IDLE
        assert core.index == exit_index

    core.update_control_inputs(manual_start=True)
    core.tick()
    assert core.last_target == core.route.waypoints[exit_index].pose
    core.update_pose(core.get_current_waypoint().pose)
    core.tick()
    assert core.index == exit_index + 1
    assert core.status == follower.FollowerStatus.RUNNING
    assert all(wp.segment_is_fixed for wp in task_a_route[exit_index:])
    assert not {'G', 'O2', 'O11'}.intersection(labels[exit_index:])
