"""補正済み経路の座標・局所補正・属性を保持する間引きを検査する。"""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'src/route_survey/tools'), str(ROOT / 'src/geo_pose_converter'),
               str(ROOT / 'src/route_planner')]
from thin_corrected_route import generate, read_csv, select_rows, POSE_FIELDS
from geo_pose_converter.geo_core import LlhPoint, llh_to_enu, load_projection_config_from_yaml
from route_planner.route_builder import RouteBuilder

ROUTES = ROOT / 'src/route_planner/routes'
SOURCE = ROUTES / 'tsukuba2026_r005'
REFERENCE = ROUTES / 'tsukuba2026_5m'
OUTPUT = ROUTES / 'tsukuba2026_r005_thinned'


def coordinates(rows):
    projection = load_projection_config_from_yaml(str(SOURCE / 'projection.yaml'))
    return np.array([(p.x, p.y) for p in (
        llh_to_enu(LlhPoint(float(r['latitude']), float(r['longitude']), projection.origin_altitude), projection)
        for r in rows)])


def test_only_original_rows_are_removed_and_corrected_neighborhoods_are_intact():
    corrected_count = removed_count = 0
    for part in ['part1.csv', 'part2.csv']:
        rows = read_csv(SOURCE / 'fixed' / part)
        reference = read_csv(REFERENCE / 'fixed' / part)
        result = read_csv(OUTPUT / 'fixed' / part)
        lookup = {r['label']: i for i, r in enumerate(rows)}
        indices = [lookup[r['label']] for r in result]
        assert indices == sorted(set(indices))
        assert result == [rows[i] for i in indices]
        kept = set(indices)
        assert {0, len(rows) - 1} <= kept
        for i, row in enumerate(rows):
            corrected = any(row[k] != reference[i][k] for k in POSE_FIELDS)
            if corrected:
                corrected_count += 1
                assert {j for j in (i - 1, i, i + 1) if 0 <= j < len(rows)} <= kept
            if row['line_is_stop'] != '0' or row['signal_is_stop'] != '0' or row['label'].startswith('E'):
                assert i in kept
            if i and any(row[k] != rows[i - 1][k]
                         for k in ('heading_deg', 'right_is_open', 'left_is_open', 'isnot_skipnum')):
                assert {i - 1, i} <= kept
        removed_count += len(rows) - len(result)
    assert corrected_count == 147
    assert removed_count == 40


def test_actual_projected_path_has_only_rounding_scale_deviation():
    original = read_csv(SOURCE / 'fixed/waypoints.csv')
    result = read_csv(OUTPUT / 'fixed/waypoints.csv')
    lookup = {r['label']: i for i, r in enumerate(original)}
    indices = [lookup[r['label']] for r in result]
    xy = coordinates(original)
    for a, b in zip(indices, indices[1:]):
        chord = xy[b] - xy[a]
        length = np.linalg.norm(chord)
        assert length <= 5.000001
        if a + 1 == b:
            continue
        assert length > 0
        along = (xy[a:b + 1] - xy[a]) @ chord / length
        cross = np.abs(np.cross(chord, xy[a:b + 1] - xy[a])) / length
        assert max(cross) <= 1e-6
        assert min(along) >= -1e-9 and max(along) <= length + 1e-9
        assert min(np.diff(along)) >= -1e-9


def test_fixed_representations_snapshot_and_unchanged_graph_agree():
    rows = read_csv(OUTPUT / 'fixed/waypoints.csv')
    assert len(rows) == 1485
    assert rows == read_csv(OUTPUT / 'fixed/part1.csv') + read_csv(OUTPUT / 'fixed/part2.csv')
    assert rows == json.loads((OUTPUT / 'survey.json').read_text())['waypoints']
    for path in (SOURCE / 'variable').rglob('*'):
        if path.is_file():
            assert path.read_bytes() == (OUTPUT / path.relative_to(SOURCE)).read_bytes()
    for name in ['projection.yaml', 'route_config.yaml', 'route_config_task_a.yaml']:
        assert (SOURCE / name).read_bytes() == (OUTPUT / name).read_bytes()
    manifest = json.loads((OUTPUT / 'thinning.json').read_text())
    for name, expected in manifest['source_route_files_sha256'].items():
        assert hashlib.sha256((SOURCE / name).read_bytes()).hexdigest() == expected
    snapshot = json.loads((OUTPUT / 'snapshot.json').read_text())
    for name, expected in snapshot['route_files_sha256'].items():
        assert hashlib.sha256((OUTPUT / name).read_bytes()).hexdigest() == expected
    lookup = {r['label']: r for r in rows}
    assert len(snapshot['protected_widths']) == 22
    for label, widths in snapshot['protected_widths'].items():
        assert all(lookup[label][k] == v for k, v in widths.items())


@pytest.mark.parametrize('task_a', [False, True])
def test_route_builder_preserves_all_retained_positions_and_stops(task_a):
    routes = []
    for directory in (SOURCE, OUTPUT):
        projection = load_projection_config_from_yaml(str(directory / 'projection.yaml'))
        config = 'route_config_task_a.yaml' if task_a else 'route_config.yaml'
        builder = RouteBuilder(str(directory / config), str(directory), projection=projection)
        builder.load()
        routes.append(builder.build_route('', '', []).waypoints)
    original, result = routes
    assert len(result) == (1547 if task_a else 1485)
    # 課題Aには往復で重複するラベルがあるため、行順に同じ点を対応付ける。
    position = 0
    for waypoint in result:
        while original[position].label != waypoint.label:
            position += 1
        assert waypoint == replace(original[position], index=waypoint.index)
        position += 1
    assert sum(w.line_stop for w in result) == 14
    assert [w.label for w in result if w.signal_stop] == ['E07', 'E11']


def test_regeneration_is_reproducible_and_refuses_overwrite(tmp_path):
    output = tmp_path / 'candidate'
    result = generate(SOURCE, REFERENCE, output)
    for path in OUTPUT.rglob('*.csv'):
        assert path.read_bytes() == (output / path.relative_to(OUTPUT)).read_bytes()
    assert sum(entry['source_points'] - entry['points'] for entry in result['files']) == 40
    with pytest.raises(ValueError, match='新規'):
        generate(SOURCE, REFERENCE, output)


def test_mismatched_reference_labels_are_rejected():
    rows = read_csv(SOURCE / 'fixed/part1.csv')
    reference = read_csv(REFERENCE / 'fixed/part1.csv')
    reference[0]['label'] = 'wrong'
    projection = load_projection_config_from_yaml(str(SOURCE / 'projection.yaml'))
    with pytest.raises(ValueError, match='ラベル'):
        select_rows(rows, reference, projection)


def test_collinear_backtracking_cannot_be_shortcut():
    row = read_csv(SOURCE / 'fixed/part1.csv')[0]
    rows = []
    for i, offset in enumerate([0, 0.00002, 0.00001, 0.00003]):
        rows.append(dict(row, label=f'P{i}', longitude=str(float(row['longitude']) + offset)))
    projection = load_projection_config_from_yaml(str(SOURCE / 'projection.yaml'))
    result, _ = select_rows(rows, rows, projection)
    assert result == rows
