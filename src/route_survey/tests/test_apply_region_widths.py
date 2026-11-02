"""区間幅の補間は、元の区間が許可した左右幅を広げない。"""
from pathlib import Path
import csv
import json
import subprocess
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from apply_region_widths import profile


def _region(start, end, left, right):
    return dict(start=start, end=end, left=left, right=right)


@pytest.mark.parametrize('reverse', [False, True])
def test_zero_width_side_stays_zero_across_boundary(reverse):
    widths = [(2., 0.), (0., 3.)]
    if reverse:
        widths.reverse()
    regions = [_region(0., 10., *widths[0]), _region(10., 20., *widths[1])]
    distances = np.arange(6., 15., .5)
    original = profile(regions, distances, blend=0.)
    blended = profile(regions, distances, blend=3.)
    for upper, actual in zip(original, blended):
        assert np.all(actual >= 0.)
        assert np.all(actual <= upper)
        assert np.all(actual[upper == 0.] == 0.)
        assert np.any(actual < upper)


def test_overlapping_transitions_obey_each_original_interval_limit():
    regions = [_region(0., 10., 3., 0.), _region(10., 12., 1., 4.),
               _region(12., 20., 2., 0.)]
    distances = np.arange(6., 17., .25)
    original = profile(regions, distances, blend=0.)
    blended = profile(regions, distances, blend=4.)
    for upper, actual in zip(original, blended):
        assert np.all(actual <= upper)
        assert np.all(actual[upper == 0.] == 0.)
    # 補間済みの隣接サンプルを次の境界の入力にしない。
    sparse = np.array([9., 10., 11., 12., 14.])
    for dense_values, sparse_values in zip(blended, profile(regions, sparse, blend=4.)):
        np.testing.assert_allclose(sparse_values, dense_values[np.searchsorted(distances, sparse)])


def test_sparse_waypoints_do_not_disable_boundary_limit():
    regions = [_region(0., 10., 0., 2.), _region(10., 20., 2., 0.)]
    left, right = profile(regions, np.array([10., 11., 12.]), blend=3.)
    np.testing.assert_allclose(left, [1., 4./3., 5./3.])
    np.testing.assert_array_equal(right, [0., 0., 0.])


def test_uncovered_interval_is_not_filled_by_nearby_blend():
    regions = [_region(0., 8., 2., 3.), _region(10., 20., 3., 2.)]
    left, right = profile(regions, np.array([8., 9.]), blend=4.)
    np.testing.assert_array_equal(left, [0., 0.])
    np.testing.assert_array_equal(right, [0., 0.])


def test_cli_csv_rounds_down_without_expanding_original_limits(tmp_path):
    limits = [0., .04, .09999999999999999, .1, .16, .2, .3, .6, .7, 2.55]
    expected = ['0.0', '0.0', '0.0', '0.1', '0.1', '0.2', '0.3', '0.6', '0.7', '2.5']
    source = tmp_path / 'source.csv'
    rows = [dict(label=f'WP{i}', latitude='35.1234', heading_deg='45',
                 left_is_open='0', right_is_open='0', line_is_stop='1')
            for i in range(len(limits))]
    with source.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    original_bytes = source.read_bytes()
    enu = tmp_path / 'waypoints_enu.json'
    enu.write_text(json.dumps([dict(label=row['label'], distance_from_start_m=i*10+5)
                              for i, row in enumerate(rows)]))
    widths = tmp_path / 'region_widths.csv'
    with widths.open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['start_m', 'end_m', 'name', 'side', 'offset_m'])
        for i, (left, right) in enumerate(zip(limits, reversed(limits))):
            for side, value in [('left', left), ('right', right)]:
                writer.writerow([i*10, (i+1)*10, f'区間{i}', side, value])
    output = tmp_path / 'output.csv'
    result = subprocess.run([
        sys.executable, str(Path(__file__).resolve().parents[1] / 'tools/apply_region_widths.py'),
        '--waypoints-csv', str(source), '--waypoints-enu', str(enu),
        '--region-widths', str(widths), '--output', str(output), '--blend', '3',
    ], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    with output.open() as handle:
        saved = list(csv.DictReader(handle))
    assert [row['left_is_open'] for row in saved] == expected
    assert [row['right_is_open'] for row in saved] == list(reversed(expected))
    for row, left, right in zip(saved, limits, reversed(limits)):
        assert 0. <= float(row['left_is_open']) <= left
        assert 0. <= float(row['right_is_open']) <= right
    for before, after in zip(rows, saved):
        assert {key: value for key, value in before.items() if not key.endswith('_is_open')} == {
            key: value for key, value in after.items() if not key.endswith('_is_open')}
    assert source.read_bytes() == original_bytes
