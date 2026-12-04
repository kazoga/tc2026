"""登録経路の横断禁止制約と、非幅データの保存を確認する."""
import csv
import hashlib
import io
import json
from pathlib import Path
import sys

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
sys.path.insert(0, str(ROOT / 'src/geo_pose_converter'))
from enforce_crossing_widths import enforce_crossings, reconstruct_geometry


def _inputs():
    result = PACKAGE / 'results'
    rows = list(csv.DictReader((result / 'tsukuba2026_waypoints.csv').open(newline='')))
    metadata = json.loads((result / 'tsukuba2026_crossing_constraints.json').read_text())
    regions_path = PACKAGE / 'params/tsukuba2026_regions.csv'
    assert hashlib.sha256(regions_path.read_bytes()).hexdigest() == metadata['regions_sha256']
    regions = list(csv.DictReader(regions_path.open(newline='')))
    return rows, metadata, regions


def test_only_the_crossing_width_rows_change_from_the_preserved_source():
    rows, metadata, regions = _inputs()
    source = [dict(row) for row in rows]
    original = {row['label']: row for row in metadata['widths_before_crossing_constraint']}
    assert len(original) == 37
    for row in source:
        row.update(original.get(row['label'], {}))
    serialized = io.StringIO(newline='')
    writer = csv.DictWriter(serialized, fieldnames=list(source[0]))
    writer.writeheader()
    writer.writerows(source)
    # 全列・行順・非対象の幅まで、登録時の原CSVと一致する。
    assert hashlib.sha256(serialized.getvalue().encode()).hexdigest() == metadata['source_csv_sha256']
    geometry = reconstruct_geometry(source, metadata)
    assert enforce_crossings(source, geometry, regions, metadata['arc_guard_m']) == rows
    changed = [(before, after) for before, after in zip(source, rows) if before != after]
    assert len(changed) == 37
    for before, after in changed:
        assert all(before[key] == after[key] for key in before
                   if key not in ('left_is_open', 'right_is_open'))


def test_every_crossing_is_zero_and_constraint_is_idempotent():
    rows, metadata, regions = _inputs()
    geometry = reconstruct_geometry(rows, metadata)
    for region in regions:
        for row, point in zip(rows, geometry):
            if float(region['start_m']) <= point['distance_from_start_m'] < float(region['end_m']):
                for side in ('left', 'right'):
                    if region[f'{side}_type'] == 'crossing':
                        assert float(row[f'{side}_is_open']) == 0.
    assert enforce_crossings(rows, geometry, regions, metadata['arc_guard_m']) == rows


def test_registered_parts_are_the_same_bytes_as_the_result():
    fixed = ROOT / 'src/route_planner/routes/tsukuba2026/fixed'
    first, second = [(fixed / name).read_bytes() for name in ('part1.csv', 'part2.csv')]
    assert first + second.split(b'\n', 1)[1] == (
        PACKAGE / 'results/tsukuba2026_waypoints.csv').read_bytes()


def test_changed_geometry_and_ambiguous_boundary_are_rejected():
    rows, metadata, regions = _inputs()
    changed = [dict(row) for row in rows]
    changed[0]['latitude'] = '36.0'
    with pytest.raises(ValueError, match='幾何'):
        reconstruct_geometry(changed, metadata)
    geometry = reconstruct_geometry(rows, metadata)
    geometry[0]['distance_from_start_m'] = 350.005
    with pytest.raises(ValueError, match='境界'):
        enforce_crossings(rows, geometry, regions, metadata['arc_guard_m'])
