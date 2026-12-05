"""つくば実ルートの手動停止と信号停止を、ROSノードを起動せず確認する。"""

from pathlib import Path
import sys
from types import MethodType, SimpleNamespace as NS

import pytest
import yaml

WORKSPACE = Path(__file__).resolve().parents[3]
for package in ('route_follower', 'route_planner', 'traffic_signal_recognizer',
                'geo_pose_converter'):
    sys.path.insert(0, str(WORKSPACE / 'src' / package))

from geo_pose_converter.geo_core import load_projection_config_from_yaml
from route_follower import route_follower_node as follower
from route_planner.route_builder import parse_waypoint_csv
from traffic_signal_recognizer.signal_recognition_core import (
    DetectionCandidate,
    TrafficSignalRecognitionCore,
)


@pytest.fixture(params=[
    'src/route_planner/routes/tsukuba2026',
    'src/route_planner/routes/tsukuba2026_5m',
    'maps/tsukuba2026_registered/route',
    'maps/tsukuba2026_registered_5m/route',
], ids=['source_dense', 'source_5m', 'registered_dense', 'registered_5m'])
def route_records(request):
    directory = WORKSPACE / request.param
    projection_path = directory / 'projection.yaml'
    config_path = directory / 'route_config.yaml'
    if request.param.startswith('maps/') and not (
        config_path.is_file() and projection_path.is_file()
    ):
        pytest.skip('実機登録ルート未配置')
    if request.param == 'src/route_planner/routes/tsukuba2026':
        projection_path = WORKSPACE / 'src/route_planner/routes/tsukuba2026_5m/projection.yaml'
    projection = load_projection_config_from_yaml(str(projection_path))
    config = yaml.safe_load(config_path.read_text())
    records = []
    for block in config['blocks']:
        assert block['type'] == 'fixed'
        records.extend(parse_waypoint_csv(str(directory / block['segment_id']), projection))
    return records


def make_follower(records, start_label):
    core = follower.FollowerCore(NS(info=lambda *args: None))
    node = NS(core=core, start_immediately=False)
    node._yaw_from_quat = MethodType(follower.RouteFollowerNode._yaw_from_quat, node)
    start_index = next(i for i, wp in enumerate(records) if wp.label == start_label)
    follower.RouteFollowerNode._on_route(node, NS(
        version=1, waypoints=records, start_index=start_index,
        start_waypoint_label=start_label, require_manual_start=True,
    ))
    core.tick()
    return node


def recognition_flag(node):
    return follower.RouteFollowerNode._compute_recog_flag(node)


def recognizer():
    params = yaml.safe_load((WORKSPACE / 'src/traffic_signal_recognizer/params/default.yaml')
                            .read_text())['traffic_signal_recognizer']['ros__parameters']
    return TrafficSignalRecognitionCore(
        confidence_threshold=params['confidence_threshold'],
        judge_count=params['judge_count'],
        go_status=params['go_status'],
        stop_status=params['stop_status'],
        hold_go=params['hold_go'],
        green_class_ids=params['green_class_ids'],
        red_class_ids=params['red_class_ids'],
        off_class_ids=params['off_class_ids'],
        green_class_names=params['green_class_names'],
        red_class_names=params['red_class_names'],
        off_class_names=params['off_class_names'],
    )


def send_decision(node, signal_core, candidates):
    decision = signal_core.update(candidates)
    follower.RouteFollowerNode._on_sig_recog(node, NS(data=decision.status))
    node.core.tick()
    return decision.status


def test_only_crossing_entries_are_signal_stops(route_records):
    assert {wp.label for wp in route_records if wp.signal_stop} == {'E07', 'E11'}
    assert all(not wp.line_stop for wp in route_records if wp.signal_stop)
    stops = [wp for wp in route_records if wp.line_stop or wp.signal_stop]
    assert len(stops) == 16
    assert all(wp.line_stop for wp in stops if wp.label not in {'E07', 'E11'})


@pytest.mark.parametrize('manual_label,signal_label', [('E06', 'E07'), ('E10', 'E11')])
def test_manual_stop_then_three_green_decisions_resume_crossing(
    route_records, manual_label, signal_label, stop_clock,
):
    node = make_follower(route_records, manual_label)
    core = node.core
    assert core.status == follower.FollowerStatus.IDLE
    assert recognition_flag(node) == 0
    core.update_control_inputs(manual_start=True)
    core.tick()
    core.update_pose(core.get_current_waypoint().pose)
    stop_clock.settle(core)
    core.update_hint_stat(False, 0., 0., True)
    core.tick()
    assert core.status == follower.FollowerStatus.WAITING_STOP
    assert core.get_current_waypoint_label() == manual_label
    assert recognition_flag(node) == 0

    green = [DetectionCandidate(1, 'green', 0.95)]
    signal_core = recognizer()
    for expected in (2, 2, 1):
        assert send_decision(node, signal_core, green) == expected
        assert core.status == follower.FollowerStatus.WAITING_STOP
        assert core.get_current_waypoint_label() == manual_label

    core.update_control_inputs(manual_start=True)
    core.tick()
    for _ in range(len(route_records)):
        assert core.status == follower.FollowerStatus.RUNNING
        assert recognition_flag(node) == 0
        if core.get_current_waypoint_label() == signal_label:
            break
        core.update_pose(core.get_current_waypoint().pose)
        core.tick()
    else:
        pytest.fail(f'{signal_label}へ到達しませんでした')

    core.update_pose(core.get_current_waypoint().pose)
    stop_clock.settle(core)
    core.tick()
    signal_index = core.index
    assert core.status == follower.FollowerStatus.WAITING_STOP
    assert recognition_flag(node) == 1
    core.tick()
    assert core.index == signal_index
    assert core.status == follower.FollowerStatus.WAITING_STOP

    signal_core.reset()
    red = [DetectionCandidate(0, 'red', 0.95)]
    off = [DetectionCandidate(2, 'mid', 0.95)]
    for candidates in (red, off, [], green, green, off, green, green, [], red):
        assert send_decision(node, signal_core, candidates) == 2
        assert core.status == follower.FollowerStatus.WAITING_STOP
        assert core.index == signal_index
        assert recognition_flag(node) == 1

    for expected in (2, 2):
        assert send_decision(node, signal_core, green) == expected
        assert core.status == follower.FollowerStatus.WAITING_STOP
        assert core.index == signal_index
    assert send_decision(node, signal_core, green) == 1
    assert core.status == follower.FollowerStatus.RUNNING
    assert core.index == signal_index + 1
    assert core.last_target == core.route.waypoints[signal_index + 1].pose
    assert recognition_flag(node) == 0


def test_recognition_flag_requires_signal_waypoint_and_waiting_state(route_records):
    node = make_follower(route_records, 'E06')
    for label in ('E06', 'E07', 'E10', 'E11'):
        node.core.index = next(i for i, wp in enumerate(route_records) if wp.label == label)
        for state in follower.FollowerStatus:
            node.core.status = state
            expected = int(label in {'E07', 'E11'}
                           and state == follower.FollowerStatus.WAITING_STOP)
            assert recognition_flag(node) == expected, (label, state)
