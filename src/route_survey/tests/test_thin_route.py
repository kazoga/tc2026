"""間引き経路の形状、属性、原本保持と既定ルートを検査する。"""
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
for package in ['geo_pose_converter', 'route_planner']:
    sys.path.insert(0, str(ROOT/'src'/package))
spec = importlib.util.spec_from_file_location('thin_route', ROOT/'src/route_survey/tools/thin_route.py')
thin = importlib.util.module_from_spec(spec)
spec.loader.exec_module(thin)
from route_planner.route_builder import RouteBuilder
from geo_pose_converter.geo_core import load_projection_config_from_yaml

SOURCE = ROOT/'src/route_planner/routes/tsukuba2026'
OUTPUT = SOURCE.with_name('tsukuba2026_5m')


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def non_width_digest(rows):
    geometry = [{k: v for k, v in row.items() if k not in ('left_is_open', 'right_is_open')}
                for row in rows]
    return hashlib.sha256(json.dumps(geometry, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def test_all_generated_segments_keep_geometry_attributes_and_sources():
    manifest = json.loads((OUTPUT/'thinning.json').read_text())
    count = 0
    for entry in manifest['files']:
        path = Path(entry['file'])
        assert hashlib.sha256((SOURCE/path).read_bytes()).hexdigest() == entry['source_sha256']
        original, result = read(SOURCE/path), read(OUTPUT/path)
        if entry.get('selection') == 'preserved_labels':
            assert path.parts[0] == 'fixed'
            lookup = {row['label']: i for i, row in enumerate(original)}
            indices = [lookup[row['label']] for row in result]
            assert indices == sorted(set(indices))
            assert non_width_digest(result) == entry['non_width_sha256']
        else:
            assert 'selection' not in entry
            indices = thin.thin_indices(original, manifest['spacing_m'], manifest['tolerance_m'])
        assert result == [original[i] for i in indices]
        assert len(original) == entry['original_points']
        assert len(result) == entry['points']
        assert indices[0] == 0 and indices[-1] == len(original)-1
        xy = thin.coordinates(original)
        for a, b in zip(indices, indices[1:]):
            v = xy[b]-xy[a]
            assert np.linalg.norm(v) <= 5.+1e-6
            points = xy[a:b+1]
            u = np.clip((points-xy[a])@v/(v@v), 0, 1) if v@v else np.zeros(len(points))
            assert max(np.linalg.norm(points-(xy[a]+u[:, None]*v), axis=1)) <= .060001
        for i, row in enumerate(original):
            if row['line_is_stop'] != '0' or row['signal_is_stop'] != '0' or row['label'].startswith('E'):
                assert i in indices
            if i and any(row[k] != original[i-1][k] for k in ['right_is_open', 'left_is_open', 'isnot_skipnum']):
                assert i-1 in indices and i in indices
        if path.parts[0] == 'fixed':
            count += len(result)
    assert count == 1525


@pytest.mark.parametrize('task_a', [False, True])
def test_default_cards_build_thinned_route_with_stops_and_task_a(task_a):
    suffix = '_task_a' if task_a else ''
    package = ROOT/'src/route_planner'
    params = yaml.safe_load((package/f'params/tsukuba2026{suffix}.yaml').read_text())['route_planner']['ros__parameters']
    assert params['csv_base_dir'] == 'routes/tsukuba2026_5m'
    projection = load_projection_config_from_yaml(str(OUTPUT/'projection.yaml'))
    builder = RouteBuilder(str(package/params['config_yaml_path']), str(package/params['csv_base_dir']), projection=projection)
    builder.load()
    route = builder.build_route('', '', []).waypoints
    assert sum(w.line_stop for w in route) == 14
    assert [w.label for w in route if w.signal_stop] == ['E07', 'E11']
    assert not any(w.line_stop and w.signal_stop for w in route)
    assert all(w.line_stop for w in route if w.label in ('E06', 'E10'))
    assert len(route) < 1600
    labels = [w.label for w in route]
    assert labels[0] == 'WP0000' and labels[-1] == 'E17'
    assert labels.count('WP0738') == 1
    if task_a:
        assert 'O11' in labels
        gate = labels.index('G')
        assert labels[gate-1] == 'WP0738'
    else:
        assert len(route) == 1525
    xy = np.array([(w.pose.position.x, w.pose.position.y) for w in route])
    assert max(np.linalg.norm(np.diff(xy, axis=0), axis=1)) <= 5.000001


def test_both_dense_cards_still_select_original():
    for suffix in ['', '_task_a']:
        params = yaml.safe_load((ROOT/f'src/route_planner/params/tsukuba2026{suffix}_dense.yaml').read_text())['route_planner']['ros__parameters']
        assert params['csv_base_dir'] == 'routes/tsukuba2026'


def test_invalid_spacing_is_rejected():
    rows = read(SOURCE/'fixed/part1.csv')
    for spacing in [0, -1, float('nan'), float('inf')]:
        with pytest.raises(ValueError):
            thin.thin_indices(rows, spacing)
