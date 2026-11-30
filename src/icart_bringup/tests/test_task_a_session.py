"""実機を起動せず、Aの経路登録・独立保存・起動条件を確認する。"""
import csv
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np
import pytest
import yaml

from geo_pose_converter.geo_core import load_projection_config_from_yaml
from icart_bringup.hardware_core import build_real_session
from icart_bringup.record_sessions import prepare_recorded_session
from icart_bringup.recorded_route import inspect_recorded_route
from icart_bringup.session_core import load_session
from icart_bringup.task_a_registration import register_task_a_route
from route_planner.route_builder import RouteBuilder


ROOT = Path(__file__).resolve().parents[3]
SHARES = [ROOT/'src'/name for name in ('icart_bringup', 'route_planner', 'FAST_LIO', 'livox_ros_driver2')]


@pytest.fixture
def a_recorded(tmp_path):
    source = tmp_path/'source'
    shutil.copytree(ROOT/'src/route_planner/routes/tsukuba2026_5m', source)
    registered = tmp_path/'registered/route'
    (registered/'fixed').mkdir(parents=True)
    first = (source/'fixed/part1.csv').read_text().splitlines()
    second = (source/'fixed/part2.csv').read_text().splitlines()
    (registered/'fixed/waypoints.csv').write_text('\n'.join(first + second[1:])+'\n')
    (registered/'survey.json').write_text(json.dumps({'active': False}))
    (registered/'route_config.yaml').write_text(yaml.safe_dump({'blocks': [
        {'name': 'recorded', 'type': 'fixed', 'segment_id': 'fixed/waypoints.csv'}]}))
    shutil.copyfile(source/'projection.yaml', registered/'projection.yaml')
    session = registered.parent/'session'
    session.mkdir()
    shutil.copyfile(SHARES[0]/'params/hardware.yaml', session/'hardware.yaml')
    (session/'session.yaml').write_text(yaml.safe_dump({'site': 'tsukuba', 'rtk_station': 'none'}))
    return source, registered


def _load_route(session):
    projection = load_projection_config_from_yaml(session['projection_params'])
    builder = RouteBuilder(session['route_config'], session['csv_base_dir'], projection=projection)
    builder.load()
    return builder, builder.build_route(session['start_label'], session['goal_label'], [])


def test_registration_is_deterministic_and_keeps_recorded_route(a_recorded):
    source, registered = a_recorded
    original = {name: (registered/name).read_bytes() for name in (
        'fixed/waypoints.csv', 'route_config.yaml', 'projection.yaml', 'survey.json')}
    assert inspect_recorded_route(registered)['task_a_available'] is False
    first = register_task_a_route(source, registered)
    assert first['task_a_available'] is True
    assert inspect_recorded_route(registered, task_a_enabled=True)['task_a_available'] is True
    assert register_task_a_route(source, registered) == first
    assert all((registered/name).read_bytes() == content for name, content in original.items())


def test_registration_rejects_changed_stops_before_writing(a_recorded):
    source, registered = a_recorded
    file = registered/'fixed/waypoints.csv'
    text = file.read_text().replace('E04,', 'E04_CHANGED,')
    file.write_text(text)
    with pytest.raises(ValueError, match='一致しません'):
        register_task_a_route(source, registered)
    assert not (registered/'route_config_task_a.yaml').exists()
    assert not (registered/'variable').exists()


@pytest.mark.parametrize('enabled', [False, True])
def test_session_snapshot_preserves_a_topology_stops_and_order(a_recorded, tmp_path, enabled):
    source, registered = a_recorded
    register_task_a_route(source, registered)
    prepared = build_real_session(*SHARES, 'tsukuba', route_directory=registered,
                                  station='none', task_a_enabled=enabled)
    output = tmp_path/'run/session'
    prepared.write(output)
    source_projection = yaml.safe_load((registered/'projection.yaml').read_text())
    assert yaml.safe_load((output/'projection.yaml').read_text()) == source_projection
    source_stops = {}
    with (registered/'fixed/waypoints.csv').open() as stream:
        for row in csv.DictReader(stream):
            if int(row['line_is_stop']) or int(row['signal_is_stop']):
                source_stops[row['label']] = (bool(int(row['line_is_stop'])), bool(int(row['signal_is_stop'])))
    shutil.rmtree(source)
    shutil.rmtree(registered.parent)
    session = load_session(output/'session.yaml', 'real')
    builder, route = _load_route(session)
    assert session['task_a_enabled'] is enabled
    stops = {wp.label: (wp.line_stop, wp.signal_stop) for wp in route.waypoints if wp.line_stop or wp.signal_stop}
    assert stops == source_stops
    assert stops['E04'] == (True, False)
    assert stops['E07'] == stops['E11'] == (False, True)
    labels = [wp.label for wp in route.waypoints]
    if enabled:
        assert [block['type'] for block in builder.blocks] == ['fixed', 'variable', 'fixed']
        assert builder.blocks[1]['checkpoints'] == ['O11', 'O13']
        assert labels.count('G') == 2 and labels.count('O11') == labels.count('O13') == 1
        sequence = [label for label in labels if label in ('O11', 'O13')]
        assert sequence == ['O13', 'O11']
        assert labels.index('E04') < labels.index('G') < labels.index('O11') < len(labels)-1-labels[::-1].index('G') < labels.index('WP0739')
        assert session['task_a_entry_label'] == 'E04'
        assert session['task_a_exit_label'] == 'WP0739'
        assert (output/'routes/variable/nodes.csv').is_file()
        assert (output/'routes/variable/edges.csv').is_file()
        assert len(list((output/'routes/variable/segments').glob('*.csv'))) == 13
    else:
        assert len(route.waypoints) == 1525
        assert 'G' not in labels and 'O11' not in labels
        assert 'task_a_exit_label' not in session


@pytest.mark.parametrize('reference', ['../outside.csv', '/tmp/outside.csv', 'variable/external.csv'])
def test_task_a_rejects_external_references_before_output(a_recorded, tmp_path, reference):
    source, registered = a_recorded
    register_task_a_route(source, registered)
    edges = registered/'variable/edges.csv'
    edges.write_text(edges.read_text().replace('variable/segments/edge_G_O2.csv', reference, 1))
    if reference == 'variable/external.csv':
        outside = tmp_path/'outside.csv'
        outside.write_text('outside')
        (registered/reference).symlink_to(outside)
    with pytest.raises(ValueError, match='相対パス|経路外'):
        build_real_session(*SHARES, 'tsukuba', route_directory=registered,
                           station='none', task_a_enabled=True)
    with pytest.raises(ValueError, match='相対パス|経路外'):
        inspect_recorded_route(registered, task_a_enabled=True)


@pytest.mark.parametrize('localization_mode,rtk_primary', [('gnss', False), ('icp', False)])
def test_task_a_requires_icp_rtk_before_saving(a_recorded, tmp_path, localization_mode, rtk_primary):
    source, registered = a_recorded
    register_task_a_route(source, registered)
    output = tmp_path/'runs'
    with pytest.raises(ValueError, match='ICP＋RTK'):
        prepare_recorded_session(SHARES, route_directory=registered, output_root=output,
                                 localization_mode=localization_mode, rtk_primary=rtk_primary,
                                 task_a_enabled=True)
    assert not output.exists()


def test_task_a_recorded_session_propagates_selection(a_recorded, tmp_path):
    source, registered = a_recorded
    register_task_a_route(source, registered)
    map_dir = tmp_path/'map'
    map_dir.mkdir()
    np.save(map_dir/'points.npy', np.zeros((120, 3)))
    np.save(map_dir/'anchors.npy', np.tile(np.eye(4), (2, 1, 1)))
    projection = yaml.safe_load((registered/'projection.yaml').read_text())['/**']['ros__parameters']
    manifest = dict(schema=1, projection=projection)
    for key, filename in [('points', 'points.npy'), ('base_anchors', 'anchors.npy')]:
        manifest[key] = dict(path=filename, sha256=hashlib.sha256((map_dir/filename).read_bytes()).hexdigest())
    manifest_path = map_dir/'map_manifest.json'
    manifest_path.write_text(json.dumps(manifest))
    output = prepare_recorded_session(SHARES, route_directory=registered, output_root=tmp_path/'runs',
                                      localization_mode='icp', rtk_primary='true', task_a_enabled='true',
                                      icp_map_manifest=str(manifest_path))
    session = load_session(output, 'real')
    assert session['task_a_enabled'] is True and session['icp_rtk_primary'] is True
    assert session['task_a_entry_label'] == 'E04' and session['task_a_exit_label'] == 'WP0739'
    assert _load_route(session)[0].blocks[1]['type'] == 'variable'
