"""補正済み経路の形状、信号付近の幅制約、保存物の整合を検査する。"""
import csv
import hashlib
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'src/route_planner'), str(ROOT / 'src/geo_pose_converter')]
from geo_pose_converter.geo_core import load_projection_config_from_yaml
from route_planner.route_builder import RouteBuilder

ROUTE = ROOT / 'src/route_planner/routes/tsukuba2026_r005'
PROTECTED = ('WP1171 WP1175 WP1179 WP1182 WP1185 WP1187 WP1188 WP1194 '
             'WP2946 WP2947 WP2949 WP2952 WP2953 WP2954 WP2956 WP2960 '
             'WP2961 WP2963 WP2964 WP2968 WP2971 WP2973').split()
ZERO_RIGHT = {'WP1188', 'WP1194', 'WP2971', 'WP2973'}


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def test_r005_geometry_stops_and_labels_are_fixed():
    rows = read(ROUTE / 'fixed/waypoints.csv')
    geometry = [{k: v for k, v in row.items() if k not in ('left_is_open', 'right_is_open')}
                for row in rows]
    digest = hashlib.sha256(json.dumps(geometry, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    assert digest == '6c4a59251f6c9751616955ae660b93ecbcf9ade78e4e6d306e63a8705a2afb19'
    assert len(rows) == 1525
    assert read(ROUTE / 'fixed/part1.csv') + read(ROUTE / 'fixed/part2.csv') == rows
    assert json.loads((ROUTE / 'survey.json').read_text())['waypoints'] == rows


def test_widths_match_reviewed_source_except_protected_signal_corridors():
    source = {row['label']: row for row in read(ROOT / 'src/route_survey/results/tsukuba2026_waypoints.csv')}
    actual = {row['label']: row for row in read(ROUTE / 'fixed/waypoints.csv')}
    assert set(PROTECTED) <= actual.keys()
    for label, row in actual.items():
        if label in PROTECTED:
            assert float(row['left_is_open']) == .2
            assert float(row['right_is_open']) == (0. if label in ZERO_RIGHT else .2)
        else:
            for key in ('left_is_open', 'right_is_open'):
                assert row[key] == source[label][key]


def test_snapshot_hashes_match_all_route_files():
    snapshot = json.loads((ROUTE / 'snapshot.json').read_text())
    assert set(snapshot['protected_widths']) == set(PROTECTED)
    for relative, expected in snapshot['route_files_sha256'].items():
        assert hashlib.sha256((ROUTE / relative).read_bytes()).hexdigest() == expected
    assert snapshot['selected_set_matches_route_files'] is False
    survey = json.loads((ROUTE / 'survey.json').read_text())
    assert survey['production_activated'] is False


@pytest.mark.parametrize('task_a', [False, True])
def test_builder_uses_updated_widths_and_keeps_task_a_and_signal_stops(task_a):
    projection = load_projection_config_from_yaml(str(ROUTE / 'projection.yaml'))
    config = 'route_config_task_a.yaml' if task_a else 'route_config.yaml'
    builder = RouteBuilder(str(ROUTE / config), str(ROUTE), projection=projection)
    builder.load()
    waypoints = builder.build_route('', '', []).waypoints
    assert len(waypoints) == (1587 if task_a else 1525)
    expected = {row['label']: row for row in read(ROUTE / 'fixed/waypoints.csv')}
    for waypoint in waypoints:
        if waypoint.label in expected:
            row = expected[waypoint.label]
            assert waypoint.left_open == float(row['left_is_open'])
            assert waypoint.right_open == float(row['right_is_open'])
    assert sum(w.line_stop for w in waypoints) == 14
    assert [w.label for w in waypoints if w.signal_stop] == ['E07', 'E11']
    if task_a:
        labels = [w.label for w in waypoints]
        assert 'O11' in labels and 'O13' in labels
