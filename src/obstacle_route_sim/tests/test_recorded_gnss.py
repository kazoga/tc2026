"""時間・空間・受信状態の欠測を混同せず品質を再利用する."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


TOOLS = Path(__file__).parents[1] / 'tools'
spec = importlib.util.spec_from_file_location('recorded_gnss_core', TOOLS / 'recorded_gnss_core.py')
core = importlib.util.module_from_spec(spec)
spec.loader.exec_module(core)
PROJECTION = dict(origin_latitude=35.6, origin_longitude=139.5, origin_altitude=0., map_yaw_offset_rad=0.)


def status(t, state=4, *, satellites=20, hdop=.8, heading=123., heading_std=1., age=.5):
    return [t, state, satellites, hdop, heading, heading_std, .5, age, t+.01]


def make_map(tmp_path, *, frames=None, states=None, positions=None):
    frames = frames if frames is not None else [(10., 0), (11., 0), (12., 0)]
    states = states if states is not None else [status(t) for t, _ in frames]
    root = tmp_path / 'map'
    (root / 'work').mkdir(parents=True)
    anchors = np.repeat(np.eye(4)[None, :, :], len(frames), axis=0)
    anchors[:, 0, 3] = positions if positions is not None else np.arange(len(frames))*2
    np.save(root / 'base_anchors.npy', anchors)
    (root / 'work/keyframes.json').write_text(json.dumps([
        dict(id=i, t=t, segment=s) for i, (t, s) in enumerate(frames)]))
    np.savez(root / 'work/obs_0.npz', status=np.asarray(states, dtype=float))
    (root / 'map_manifest.json').write_text(json.dumps(dict(schema=1, projection=PROJECTION,
        base_anchors=dict(path='base_anchors.npy', sha256=core.sha256(root/'base_anchors.npy')),
        source=dict(bag='/recorded/bag'), points=dict(path='points.npy', sha256='not-consumed'))))
    return root / 'map_manifest.json'


def test_enum_matches_ros_interface_without_importing_ros():
    text=(Path(__file__).parents[2]/'rtk_gps_um982_msgs/msg/RtkStatus.msg').read_text()
    for code,name in core.STATE_NAMES.items():
        line=next(line for line in text.splitlines() if f'STATE_{name}' in line)
        assert int(line.split('=')[1].strip())==code


def test_observed_receiver_unknown_is_not_missing_data(tmp_path):
    manifest=make_map(tmp_path, states=[status(10.,0),status(11.,1),status(12.,2)])
    profile=core.RecordedGnssProfile(core.build_profile(manifest))
    receiver_unknown=profile.sample(0,0)
    assert receiver_unknown['availability']=='observed'
    assert receiver_unknown['rtk_state']==0
    assert receiver_unknown['rtk_state_name']=='UNKNOWN'
    assert profile.sample(2,0)['rtk_state']==1
    assert profile.sample(4,0)['rtk_state']==2
    outside=profile.sample(20,0)
    assert outside['availability']=='unknown' and outside['rtk_state'] is None
    assert profile.sample(1,0)['availability']=='observed'
    assert profile.sample(0,1.000001)['availability']=='unknown'


def test_time_gap_is_not_replaced_with_adjacent_fix(tmp_path):
    manifest=make_map(tmp_path,states=[status(10.,4),status(12.,4)])
    data=core.build_profile(manifest)
    assert data['samples'][1]['availability']=='gap'
    assert data['samples'][1]['reason']=='status_time_gap'
    sample=core.RecordedGnssProfile(data).sample(2,0)
    assert sample['availability']=='gap' and sample['rtk_state'] is None
    assert data['provenance']['error_sigma_estimated'] is False


def test_tolerance_boundary_and_noninterpolation(tmp_path):
    manifest=make_map(tmp_path,states=[status(10.2,3),status(11.20001,4),status(12.,4)])
    samples=core.build_profile(manifest)['samples']
    assert samples[0]['rtk_state']==3 and samples[0]['time_delta_s']==pytest.approx(.2)
    assert samples[1]['availability']=='gap'


def test_status_does_not_cross_segment_boundary(tmp_path):
    manifest=make_map(tmp_path,frames=[(10.,0),(10.1,0),(10.2,1),(11.,1)],
                      states=[status(10.1,4),status(11.,3)])
    samples=core.build_profile(manifest)['samples']
    assert samples[1]['rtk_state']==4
    assert samples[2]['availability']=='gap'
    assert samples[3]['rtk_state']==3


def test_overlapping_segment_clocks_are_ambiguous(tmp_path):
    manifest=make_map(tmp_path,frames=[(10.,0),(11.,0),(10.,1),(11.,1)])
    samples=core.build_profile(manifest)['samples']
    assert all(s['availability']=='gap' and s['reason']=='overlapping_segment_time' for s in samples)


def test_nearest_status_in_overlapping_clock_range_is_not_assumed_to_belong(tmp_path):
    manifest=make_map(tmp_path,frames=[(10.,0),(11.,0),(10.1,1),(12.,1)],
                      states=[status(10.1,4),status(12.,3)])
    first=core.build_profile(manifest)['samples'][0]
    assert first['availability']=='gap'
    assert first['reason']=='overlapping_status_segment_time'


def test_same_location_selects_conservative_state_deterministically(tmp_path):
    manifest=make_map(tmp_path,states=[status(10.,4),status(11.,2),status(12.,0)],positions=[0,0,0])
    data=core.build_profile(manifest)
    for samples in (data['samples'],list(reversed(data['samples']))):
        alternate=dict(data,samples=samples)
        assert core.RecordedGnssProfile(alternate).sample(0,0)['rtk_state']==0
    # 最短距離を優先し、遠い低品質の記録で置き換えない。
    data['samples'][2]['x']=.5
    assert core.RecordedGnssProfile(data).sample(0,0)['rtk_state']==2


def test_colocated_gap_does_not_inherit_fix(tmp_path):
    manifest=make_map(tmp_path,states=[status(10.,4),status(12.,4)],positions=[0,0,0])
    assert core.RecordedGnssProfile(core.build_profile(manifest)).sample(0,0)['availability']=='gap'


def test_duplicate_status_timestamp_uses_conservative_state(tmp_path):
    manifest=make_map(tmp_path,states=[status(10.,4),status(10.,1),status(11.,3),status(12.,4)])
    assert core.build_profile(manifest)['samples'][0]['rtk_state']==1


def test_invalid_quality_is_missing_and_raw_values_are_preserved(tmp_path):
    manifest=make_map(tmp_path,states=[status(10.,2,hdop=0,heading_std=0,age=-1),
                                      status(11.,0,hdop=math.nan,satellites=-1),status(12.,4)])
    data=core.build_profile(manifest)
    first=data['samples'][0]
    assert first['hdop'] is None and first['heading_stddev_deg'] is None
    assert first['heading_deg'] is None and first['correction_age_s'] is None
    assert first['raw_quality']['heading_stddev_deg']==0
    assert first['raw_quality']['heading_deg']==123
    assert first['raw_quality']['baseline_length_m']==.5
    assert 'baseline_length_m' not in first
    assert data['samples'][1]['num_satellites'] is None
    json.dumps(data,allow_nan=False)


def test_no_observations_stays_gap(tmp_path):
    manifest=make_map(tmp_path,states=[])
    assert all(s['availability']=='gap' for s in core.build_profile(manifest)['samples'])


def test_hash_alignment_and_projection_rejected(tmp_path):
    manifest=make_map(tmp_path)
    data=core.build_profile(manifest)
    assert set(data['provenance']['sources'])=={'map_manifest','base_anchors','keyframes','observations'}
    core.RecordedGnssProfile(data,expected_projection=PROJECTION)
    with pytest.raises(ValueError,match='projection mismatch'):
        core.RecordedGnssProfile(data,expected_projection=dict(PROJECTION,origin_latitude=35.7))
    with (manifest.parent/'base_anchors.npy').open('ab') as stream:
        stream.write(b'changed')
    with pytest.raises(ValueError,match='hash mismatch'):
        core.build_profile(manifest)


@pytest.mark.parametrize('field,value', [('coverage_radius_m',0),('coverage_radius_m',math.inf),
                                        ('max_time_delta_s',-1),('max_time_delta_s',math.nan)])
def test_invalid_parameters_rejected(tmp_path,field,value):
    with pytest.raises(ValueError):
        core.build_profile(make_map(tmp_path),**{field:value})


def test_malformed_profile_and_nonfinite_query_rejected(tmp_path):
    data=core.build_profile(make_map(tmp_path))
    malformed=copy.deepcopy(data);malformed['samples'][0]['hdop']=math.nan
    with pytest.raises(ValueError):
        core.RecordedGnssProfile(malformed)
    profile=core.RecordedGnssProfile(data)
    with pytest.raises(ValueError):
        profile.sample(math.inf,0)
    json.dumps(profile.sample(1.7e308,1.7e308),allow_nan=False)


def test_loaded_bad_quality_cannot_become_valid_receiver_data(tmp_path):
    data=core.build_profile(make_map(tmp_path))
    for key,value in [('rtk_state',True),('num_satellites',-1),('hdop',0),
                      ('heading_stddev_deg',0),('correction_age_s',-1),('hdop','0.5')]:
        malformed=copy.deepcopy(data);malformed['samples'][0][key]=value
        with pytest.raises(ValueError):
            core.RecordedGnssProfile(malformed)


def test_cli_generates_json_and_refuses_overwrite(tmp_path):
    manifest=make_map(tmp_path)
    output=tmp_path/'profile.json'
    cmd=[sys.executable,str(TOOLS/'build_recorded_gnss_profile.py'),'--manifest',str(manifest),
         '--output',str(output)]
    result=subprocess.run(cmd,capture_output=True,text=True,timeout=30)
    assert result.returncode==0,result.stderr
    original=output.read_bytes()
    loaded=core.RecordedGnssProfile.load(output,expected_projection=PROJECTION)
    assert loaded.sample(0,0)['rtk_state']==4
    assert subprocess.run(cmd,capture_output=True,text=True,timeout=30).returncode!=0
    assert output.read_bytes()==original
