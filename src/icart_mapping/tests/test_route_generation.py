import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from icart_mapping.rtk_report import summarize
from icart_mapping.route_generation import (
    REQUIRED_INPUT_HASH_FILES, ROUTE_REVIEW_SCHEMA, route_rows, build_route, validate_route_result,
)
from icart_bringup.hardware_core import with_antenna_ground_height, geometry, read_yaml
from geo_pose_converter.geo_core import ProjectionConfig
from icp_localization.registration import sha256

ROOT = Path(__file__).resolve().parents[3]


def test_ground_height_converts_from_ground_to_axle_and_preserves_original():
    original = read_yaml(ROOT/'src/icart_bringup/params/hardware.yaml')
    updated = with_antenna_ground_height(original, 1.12)
    assert original['gnss']['master_above_lidar_m'] == .15
    assert geometry(updated)['master'][2] == pytest.approx(1.12-.148248)
    assert geometry(updated)['slave'][2] == pytest.approx(1.12-.148248)
    assert geometry(updated)['baseline_m'] == geometry(original)['baseline_m']
    assert updated['gnss']['master_height_ground_m'] == 1.12


@pytest.mark.parametrize('height', [float('nan'), float('inf'), 0, .2, 4])
def test_bad_ground_height_rejected(height):
    with pytest.raises(ValueError):
        with_antenna_ground_height(read_yaml(ROOT/'src/icart_bringup/params/hardware.yaml'), height)


def test_time_weighted_rtk_includes_unknown_and_recovery():
    status = [[t, state, 30, .8, .5, .1, .15] for t, state in [(0,4),(.5,4),(1,3),(1.5,3),(2,4),(4,4)]]
    odom = [[t, 1 if t<2 else 0] for t in np.arange(0,5,.25)]
    s, timeline = summarize(status, odom, 0, 5)
    assert s['groups']['moving']['duration_s'] == pytest.approx(2)
    assert s['groups']['moving']['fix_percent'] == pytest.approx(50)
    assert s['groups']['stopped']['unknown_s'] == pytest.approx(1)
    assert [v['duration_s'] for v in s['fix_losses']] == pytest.approx([1,1])
    assert sum(v[1] for v in timeline) == pytest.approx(5)


def test_missing_speed_and_final_nonfix_are_not_hidden():
    status = [[t, 4 if t<1 else 3, 20, 1, 3, .1, .15] for t in range(5)]
    s, _ = summarize(status, [[0,0]], 0,5)
    assert s['groups']['motion_unknown']['duration_s'] == 4
    assert s['fix_losses'][-1]['recovered'] is False
    assert s['max_fix_loss_s'] == 4
    assert s['groups']['motion_unknown']['correction_stale_s'] == 4


def fixture_map(tmp_path):
    session = tmp_path/'capture/session'; session.mkdir(parents=True)
    projection = vars(ProjectionConfig(35.65,139.5,0.))
    for name, value in [('session.yaml',dict(site='inagi', rtk_station='none')), ('station.yaml',{}),
                        ('um982.yaml',{}), ('projection.yaml',{'/**':{'ros__parameters':projection}}),
                        ('hardware.yaml', with_antenna_ground_height(read_yaml(ROOT/'src/icart_bringup/params/hardware.yaml'),1.12))]:
        (session/name).write_text(yaml.safe_dump(value))
    directory = tmp_path/'map'; directory.mkdir()
    (directory/'hardware.yaml').write_bytes((session/'hardware.yaml').read_bytes())
    anchors=np.repeat(np.eye(4)[None],3,axis=0);anchors[:,0,3]=[0,1,2]
    # Dense observed ground with a curb on the left.
    x,y=np.meshgrid(np.arange(-1,3,.04),np.arange(-1,1,.04))
    points=np.c_[x.ravel(),y.ravel(),np.where(y.ravel()>.75,.2,0),np.full(x.size,10)]
    np.save(directory/'points.npy',points);np.save(directory/'anchors.npy',anchors)
    data=dict(schema=1,projection=projection,points=dict(path='points.npy',sha256=sha256(directory/'points.npy')),
              base_anchors=dict(path='anchors.npy',sha256=sha256(directory/'anchors.npy')))
    manifest=directory/'map_manifest.json';manifest.write_text(json.dumps(data))
    (directory/'status.json').write_text(json.dumps(dict(state='complete')))
    return manifest,session,anchors,points


def test_map_route_has_shared_projection_zero_avoidance_and_stop(tmp_path):
    manifest,session,_,_=fixture_map(tmp_path)
    output=tmp_path/'result'
    result=build_route(manifest,session,output)
    assert result['schema'] == ROUTE_REVIEW_SCHEMA == 1
    assert set(result['input_hashes']) == set(REQUIRED_INPUT_HASH_FILES)
    route,data=validate_route_result(output)
    assert route['count']==2
    assert result['widths_applied'] is False
    assert any(r['left']>0 for r in result['candidates'])
    assert route['unknown_width']==route['count']
    survey=json.loads((output/'route/survey.json').read_text())
    assert survey['waypoints'][-1]['line_is_stop']==1
    assert (output/'session/hardware.yaml').read_bytes()==(session/'hardware.yaml').read_bytes()
    with (output/'route/fixed/waypoints.csv').open('a') as f:f.write('\n')
    with pytest.raises(ValueError,match='変更'):
        validate_route_result(output)


def test_every_recording_setting_hash_is_required_and_checked(tmp_path):
    manifest, session, _, _ = fixture_map(tmp_path)
    output = tmp_path/'result'
    review = build_route(manifest, session, output)
    review_file = output/'route_review.json'
    for name in REQUIRED_INPUT_HASH_FILES:
        target = output/name
        original = target.read_bytes()
        target.write_bytes(original + b'\n')
        with pytest.raises(ValueError, match='走行設定が変更'):
            validate_route_result(output)
        # 設定が変更された後に対応hashだけを消しても、確認を省略できない。
        omitted = {**review, 'input_hashes': dict(review['input_hashes'])}
        del omitted['input_hashes'][name]
        review_file.write_text(json.dumps(omitted))
        with pytest.raises(ValueError, match='必須のハッシュ'):
            validate_route_result(output)
        review_file.write_text(json.dumps(review))
        target.unlink()
        with pytest.raises(ValueError, match='走行設定が変更'):
            validate_route_result(output)
        target.write_bytes(original)
    assert validate_route_result(output)[0]['count'] == 2


def test_route_review_requires_schema_and_well_formed_metadata(tmp_path):
    manifest, session, _, _ = fixture_map(tmp_path)
    output = tmp_path/'result'
    review = build_route(manifest, session, output)
    review_file = output/'route_review.json'
    invalid = [None, [], 'not an object']
    invalid += [{**review, 'schema': value} for value in (None, True, 0, 2, '1')]
    invalid += [{**review, 'input_hashes': value} for value in (None, [], {}, 'invalid')]
    invalid += [{**review, 'map_manifest': value} for value in (None, '', [])]
    for key in ('manifest_sha256', 'route_csv_sha256'):
        invalid += [{**review, key: value} for value in (None, 1, 'invalid', 'z'*64)]
    invalid.append({**review, 'input_hashes': {**review['input_hashes'], 'session/hardware.yaml': None}})
    for key in ('schema', 'input_hashes', 'map_manifest', 'manifest_sha256', 'route_csv_sha256'):
        invalid.append({name: value for name, value in review.items() if name != key})
    for malformed in invalid:
        review_file.write_text(json.dumps(malformed))
        with pytest.raises(ValueError):
            validate_route_result(output)
    review_file.write_text('{')
    with pytest.raises(ValueError, match='JSON'):
        validate_route_result(output)
    review_file.unlink()
    with pytest.raises(ValueError, match='JSON'):
        validate_route_result(output)


def test_route_review_reports_invalid_csv_shape_as_validation_error(tmp_path):
    manifest, session, _, _ = fixture_map(tmp_path)
    output = tmp_path/'result'
    review = build_route(manifest, session, output)
    csv_file = output/'route/fixed/waypoints.csv'
    for text in ('label\n0\n1\n', 'left_is_open,right_is_open\n0,\n0,0\n',
                 'left_is_open,right_is_open\nnan,0\n0,0\n'):
        csv_file.write_text(text)
        review['route_csv_sha256'] = sha256(csv_file)
        (output/'route_review.json').write_text(json.dumps(review))
        with pytest.raises(ValueError, match='回避幅'):
            validate_route_result(output)


def test_route_rejects_reverse_and_gaps(tmp_path):
    _,_,a,p=fixture_map(tmp_path)
    a[1,0,3]=5
    with pytest.raises(ValueError,match='欠落'):route_rows(a,p)
    a[:,0,3]=[0,-1,-2]
    with pytest.raises(ValueError,match='後退'):route_rows(a,p)


def test_route_rejects_changed_hardware(tmp_path):
    manifest,session,_,_=fixture_map(tmp_path)
    (session/'hardware.yaml').write_text('different')
    with pytest.raises(ValueError,match='取付'):build_route(manifest,session,tmp_path/'result')


def test_split_rosbag_rtk_analysis_uses_wheel_speed_and_keeps_input(tmp_path):
    import sqlite3
    from rclpy.serialization import serialize_message
    from rtk_gps_um982_msgs.msg import RtkStatus
    from nav_msgs.msg import Odometry
    from icart_mapping.rtk_report import export_report
    bag=tmp_path/'bag';bag.mkdir()
    paths=[]
    for partition in range(2):
        name=f'{partition}.db3';paths.append(name)
        with sqlite3.connect(bag/name) as db:
            db.execute('create table topics(id integer,name text,type text)')
            db.executemany('insert into topics values(?,?,?)',[(1,'/rtk_gps/rtk_status','rtk_gps_um982_msgs/msg/RtkStatus'),
                           (2,'/ypspur_ros/odom','nav_msgs/msg/Odometry')])
            db.execute('create table messages(topic_id integer,timestamp integer,data blob)')
            for i in range(10):
                t=partition+i*.1
                r=RtkStatus();r.rtk_state=4 if partition==0 else 3;r.num_satellites=30;r.hdop=.8;r.correction_age_s=.2
                o=Odometry();o.twist.twist.linear.x=1.
                for tid,msg in [(1,r),(2,o)]:
                    db.execute('insert into messages values(?,?,?)',(tid,int(t*1e9),serialize_message(msg)))
    (bag/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information':dict(storage_identifier='sqlite3',
        relative_file_paths=paths,starting_time=dict(nanoseconds_since_epoch=0),duration=dict(nanoseconds=2_000_000_000))}))
    before={p.name:sha256(p) for p in bag.iterdir()}
    report=export_report(bag,tmp_path/'report')
    assert report['groups']['moving']['fix_percent']==pytest.approx(50)
    assert report['max_fix_loss_s']==pytest.approx(1)
    assert report['first_fix_s']==0
    assert {p.name:sha256(p) for p in bag.iterdir()}==before
    assert (tmp_path/'report/rtk_overview.png').is_file()


def test_width_adoption_writes_new_route_and_rejects_mount_changes(tmp_path):
    manifest,session,_,_=fixture_map(tmp_path)
    original=tmp_path/'initial';approved=tmp_path/'approved'
    build_route(manifest,session,original)
    before=sha256(original/'route/fixed/waypoints.csv')
    result=build_route(manifest,session,approved,apply_widths=True)
    assert result['widths_applied']
    assert sha256(original/'route/fixed/waypoints.csv')==before
    survey=json.loads((approved/'route/survey.json').read_text())
    assert any(r['left_is_open']>0 for r in survey['waypoints'])
    (approved/'session/hardware.yaml').write_text('changed')
    with pytest.raises(ValueError,match='走行設定が変更'):validate_route_result(approved)


def test_generated_route_connects_to_icp_launch_without_starting_nodes(tmp_path, monkeypatch):
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    manifest,session,_,_=fixture_map(tmp_path)
    output=tmp_path/'result'
    build_route(manifest,session,output)
    spec=importlib.util.spec_from_file_location('park_recorded_launch',ROOT/'src/icart_bringup/launch/recorded_route.launch.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module,'get_package_share_directory',lambda p:str(ROOT/'src'/('FAST_LIO' if p=='fast_lio' else p)))
    monkeypatch.setattr(module,'validate_domain',lambda *_:None)
    context=LaunchContext()
    context.launch_configurations.update({a.name:perform_substitutions(context,a.default_value)
        for a in module.generate_launch_description().entities if isinstance(a,DeclareLaunchArgument)})
    context.launch_configurations.update(route_directory=str(output/'route'),localization_mode='icp',
        icp_map_manifest=str(manifest),output_root=str(tmp_path/'runs'))
    actions=module.setup(context)
    args=dict(actions[0].launch_arguments)
    generated=read_yaml(Path(args['session']))
    hardware=read_yaml(Path(args['session']).parent/'hardware.yaml')
    assert generated['localization_mode']=='icp'
    assert generated['icp_map_manifest']==str(manifest)
    assert hardware['gnss']['master_height_ground_m']==1.12
    assert args['start_ui']=='false'


def test_optimized_route_uses_five_metre_rule_not_dense_point_spacing():
    a=np.repeat(np.eye(4)[None],101,axis=0);a[:,0,3]=np.linspace(0,20,101)
    points=np.array([[0,0,0,10],[20,0,0,10]],float)
    rows,_=route_rows(a,points)
    assert 4 <= len(rows) <= 6
    assert rows[0]['reason']=='start'
    assert rows[-1]['line_is_stop']==1
    assert all(np.linalg.norm(np.array([b['x']-v['x'],b['y']-v['y']])) >= .3 for v,b in zip(rows,rows[1:]))


def test_heading_change_uses_shared_turn_rule_and_minimum_travel():
    from route_survey.survey_core import waypoint_reason
    assert waypoint_reason(.9,np.radians(30),0) is None
    assert waypoint_reason(1.,np.radians(30),0)=='turn'
    assert waypoint_reason(4.9,0,0) is None
    assert waypoint_reason(5.,0,0)=='distance'
    assert waypoint_reason(1.,np.radians(-179),np.radians(179)) is None


@pytest.mark.parametrize('site', ['inagi', 'tsukuba'])
def test_session_and_map_inputs_accept_both_supported_sites(tmp_path, monkeypatch, site):
    import icart_mapping.job
    from icart_mapping.recording_context import map_inputs
    session = tmp_path/'session'
    session.mkdir()
    (session/'session.yaml').write_text(yaml.safe_dump(dict(site=site, environment='real')))
    for name in ('hardware.yaml', 'projection.yaml', 'station.yaml', 'um982.yaml'):
        (session/name).write_text('{}')
    monkeypatch.setattr(icart_mapping.job, 'inspect_bag', lambda path: {})
    inputs = map_inputs(tmp_path/'bag', session)
    assert inputs['hardware'] == str(session/'hardware.yaml')
    assert inputs['projection'] == str(session/'projection.yaml')
