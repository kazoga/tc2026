"""Recorded-map geometry must preserve observations and expose unknown ground."""
import csv
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).parents[1] / 'tools'))
from build_recorded_world import build, write_mesh
from recorded_world_core import ReconstructionConfig, grid_height, reconstruct, triangle_support, voxel_surface


def data(hole=False):
    x, y = np.meshgrid(np.arange(-1., 3.01, .06), np.arange(-1.5, 1.51, .06))
    ground = np.column_stack([x.ravel(), y.ravel(), 3. + .02 * x.ravel(), np.full(x.size, 15.)])
    if hole:
        ground = ground[~((ground[:, 0] > .5) & (ground[:, 0] < 1.5) & (abs(ground[:, 1]) < .7))]
    anchors = np.tile(np.eye(4), (3, 1, 1))
    anchors[:, 0, 3] = [0., 1., 2.]
    anchors[:, 2, 3] = 3.15 + .02 * anchors[:, 0, 3]
    return ground, anchors


def source(tmp_path, *, hole=False):
    directory = tmp_path / 'source'
    directory.mkdir()
    points, anchors = data(hole)
    np.save(directory / 'points.npy', points)
    np.save(directory / 'anchors.npy', anchors)
    (directory / 'hardware.yaml').write_text(yaml.safe_dump(dict(base_link_height_m=.15,
        mid360=dict(rpy_deg=[-.6, 26.9, 0.]))))
    sha = lambda name: hashlib.sha256((directory / name).read_bytes()).hexdigest()
    manifest = dict(schema=1, projection=dict(origin_latitude=35., origin_longitude=139.,
        origin_altitude=12., map_yaw_offset_rad=0., projection_id='test', datum='WGS84',
        map_frame_id='map', earth_frame_id='earth'),
        points=dict(path='points.npy', sha256=sha('points.npy')),
        base_anchors=dict(path='anchors.npy', sha256=sha('anchors.npy')),
        source=dict(hardware='hardware.yaml', hardware_sha256=sha('hardware.yaml')),
        height_reference='relative recorded LiDAR height')
    path = directory / 'map_manifest.json'
    path.write_text(json.dumps(manifest))
    return path


def test_supported_slope_retains_recorded_z_and_unknown_hole():
    points, anchors = data(hole=True)
    result = reconstruct(points, anchors, .15)
    assert grid_height(result['grid'], 0., 0.) == pytest.approx(3., abs=.002)
    assert grid_height(result['grid'], 1., 0.) is None
    assert grid_height(result['grid'], 2., 0.) == pytest.approx(3.04, abs=.002)
    centers = result['ground'].mean(axis=1)
    assert not np.any((centers[:, 0] > .8) & (centers[:, 0] < 1.2) & (abs(centers[:, 1]) < .4))
    normals = np.cross(result['ground'][:, 1] - result['ground'][:, 0],
                       result['ground'][:, 2] - result['ground'][:, 0])
    assert np.all(normals[:, 2] > 0)
    assert np.allclose(result['ground'][:, :, 2], 3 + .02 * result['ground'][:, :, 0], atol=.002)


def test_route_obstacle_is_retained_and_internal_voxel_faces_are_removed():
    points, anchors = data()
    obstacle = np.array([[1.05, .05, 3.55, 15.], [1.08, .08, 3.58, 15.]])
    result = reconstruct(np.vstack([points, obstacle]), anchors, .15)
    occupied = set(map(tuple, result['occupied_voxels']))
    assert tuple(np.floor(obstacle[0, :3] / .2).astype(int)) in occupied
    assert len(voxel_surface([[0, 0, 0]], .2)) == 12
    assert len(voxel_surface([[0, 0, 0], [1, 0, 0]], .2)) == 20


def test_mesh_has_valid_normals_and_no_degenerate_faces(tmp_path):
    triangles = voxel_surface([[0, 0, 0], [1, 0, 0]], .2)
    path = tmp_path / 'obstacles.obj'
    write_mesh(path, triangles)
    lines = path.read_text().splitlines()
    normals = np.array([[float(v) for v in line.split()[1:]] for line in lines if line.startswith('vn ')])
    assert len(normals) == len(triangles) * 3
    assert np.allclose(np.linalg.norm(normals, axis=1), 1)
    assert all('//' in line for line in lines if line.startswith('f '))
    with pytest.raises(ValueError, match='Degenerate'):
        write_mesh(tmp_path / 'invalid.obj', np.zeros((1, 3, 3)))


def test_complete_world_is_reproducible_and_carries_manifest_and_mount(tmp_path):
    manifest = source(tmp_path)
    output = tmp_path / 'world'
    before = manifest.read_bytes()
    result = build(manifest, output, 0, 2)
    assert result['complete'] and manifest.read_bytes() == before
    for name, digest in result['output_hashes'].items():
        assert hashlib.sha256((output / name).read_bytes()).hexdigest() == digest
    root = ET.parse(output / 'trial.sdf')
    for uri in root.findall('.//mesh/uri'):
        assert (output / uri.text).exists()
    model = root.find(".//model[@name='icart_mini']")
    pose = np.array([float(v) for v in model.findtext('pose').split()])
    assert pose[:2] == pytest.approx([0., 0.])
    assert 3.03 < pose[2] < 3.05
    assert root.find('.//sensor[@name="mid360"]/pose').text == root.find('.//sensor[@name="lio_imu"]/pose').text
    with (output / 'route.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert [r['label'] for r in rows] == ['0', '1', '2']
    assert all(float(r['left_is_open']) == float(r['right_is_open']) == 0 for r in rows)
    trial = json.loads((output / 'trial.json').read_text())
    assert trial['scenario'] == 'recorded_map' and trial['projection']['origin_altitude'] == 12.
    assert trial['source_map_manifest_sha256'] == hashlib.sha256(manifest.read_bytes()).hexdigest()
    assert trial['source_anchor_indices'] == [0, 1, 2]
    assert trial['simulation_mount']['lio_mount_pitch_deg'] == 26.9
    assert trial['spawn']['ground_clearance_m'] == .04
    world = json.loads((output / 'world.json').read_text())
    assert np.array_equal(np.load(output / 'observation_mask.npy').ravel(), world['grid']['cell_valid'])
    repeat = build(manifest, tmp_path / 'repeat', 0, 2)
    assert repeat['output_hashes'] == result['output_hashes']
    with pytest.raises(FileExistsError):
        build(manifest, output, 0, 2)


def test_changed_input_and_invalid_interval_are_rejected_before_output(tmp_path):
    manifest = source(tmp_path)
    with pytest.raises(ValueError, match='indices'):
        build(manifest, tmp_path / 'out', 0, 3)
    with (manifest.parent / 'points.npy').open('ab') as stream:
        stream.write(b'changed')
    with pytest.raises(ValueError, match='changed map input'):
        build(manifest, tmp_path / 'out', 0, 2)
    assert not (tmp_path / 'out').exists()


def test_unknown_start_support_is_rejected_without_filling_it(tmp_path):
    manifest = source(tmp_path, hole=True)
    with pytest.raises(ValueError, match='support is unobserved'):
        build(manifest, tmp_path / 'out', 1, 2)
    assert not (tmp_path / 'out').exists()


def test_invalid_geometry_and_limits_are_explicit():
    points, anchors = data()
    with pytest.raises(ValueError, match='grid'):
        reconstruct(points, anchors, .15, ReconstructionConfig(max_grid_nodes=4))
    with pytest.raises(ValueError, match='finite'):
        reconstruct(points * np.nan, anchors, .15)
    with pytest.raises(ValueError, match='Support radius'):
        ReconstructionConfig(ground_resolution=.1, support_radius=.3)
    with pytest.raises(ValueError):
        ReconstructionConfig(obstacle_voxel=0.)


def test_projection_rotation_and_cross_segment_selection_are_rejected(tmp_path):
    manifest = source(tmp_path)
    data = json.loads(manifest.read_text())
    data['projection']['map_yaw_offset_rad'] = .5
    manifest.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='zero map yaw'):
        build(manifest, tmp_path / 'out', 0, 2)
    data['projection']['map_yaw_offset_rad'] = 0.
    manifest.write_text(json.dumps(data))
    work = manifest.parent / 'work'
    work.mkdir()
    (work / 'keyframes.json').write_text(json.dumps([
        dict(segment=0, t=1.), dict(segment=0, t=2.), dict(segment=1, t=3.)]))
    with pytest.raises(ValueError, match='continuous recording segment'):
        build(manifest, tmp_path / 'out', 0, 2)
    assert not (tmp_path / 'out').exists()


def test_sparse_observed_triangle_supports_vertex_without_extrapolation():
    # Fewer than three points inside the .2m grid-node neighbourhood, while the
    # query lies inside a small observed triangle with continuous surface height.
    points = np.array([[-.1732, .1791, -.0305], [-.1235, -.1739, -.0483],
                       [.0864, .0750, -.0306]])
    assert np.count_nonzero(np.linalg.norm(points[:, :2], axis=1) <= .2) < 3
    height, valid, _ = triangle_support(points, np.array([[0., 0.], [.6, 0.]]), ReconstructionConfig())
    assert valid.tolist() == [True, False]
    assert height[0] == pytest.approx(-.0364, abs=.001)
    _, narrow, _ = triangle_support(points, np.array([[0., 0.]]),
                                    ReconstructionConfig(fallback_max_edge=.35))
    assert not narrow[0]


@pytest.mark.parametrize('kind', ['large_hole', 'height_jump', 'multiple_layers', 'vertical', 'noise'])
def test_triangle_fallback_rejects_unsupported_or_inconsistent_geometry(kind):
    points = np.array([[-.18, -.12, 0.], [.18, -.12, 0.], [0., .18, 0.]])
    if kind == 'large_hole':
        points[:, :2] *= 3
    elif kind == 'height_jump':
        points[0, 2] = .15
    elif kind == 'multiple_layers':
        points = np.vstack([points, points + [0., 0., .15]])
    elif kind == 'vertical':
        points[:, 0] = 0.
    elif kind == 'noise':
        points = np.vstack([points, [.25, .05, .12]])
    _, valid, _ = triangle_support(points, np.array([[0., 0.]]), ReconstructionConfig())
    assert not valid[0]


def test_fallback_preserves_supported_planes_and_large_unknown_holes():
    points, anchors = data(hole=True)
    baseline = reconstruct(points, anchors, .15, ReconstructionConfig(fallback_max_edge=.05))
    result = reconstruct(points, anchors, .15)
    old = np.asarray(baseline['grid']['valid'])
    assert np.array_equal(np.asarray(result['grid']['height'])[old],
                          np.asarray(baseline['grid']['height'])[old])
    assert grid_height(result['grid'], 1., 0.) is None


def test_flat_floor_separates_observation_support_from_assumed_unknown_cells():
    points, anchors = data(hole=True)
    observed = reconstruct(points, anchors, .15)
    flat = reconstruct(points, anchors, .15, ReconstructionConfig(ground_mode='flat'))
    assert np.array_equal(flat['observation_mask'], observed['observation_mask'])
    floor = np.asarray(flat['grid']['cell_valid']).reshape(flat['observation_mask'].shape)
    assert np.array_equal(flat['assumed_ground_mask'], floor & ~flat['observation_mask'])
    assert not np.any(flat['assumed_ground_mask'] & flat['observation_mask'])
    assert flat['assumed_ground_mask'].any()
    assert grid_height(observed['grid'], 1., 0.) is None
    assert grid_height(flat['grid'], 1., 0.) == pytest.approx(3.)
    assert grid_height(flat['grid'], 2., 0.) == pytest.approx(3.)
    assert flat['summary']['supported_cells'] == observed['summary']['supported_cells']
    assert flat['summary']['assumed_ground_cells'] > 0


def test_flat_floor_retains_walls_trees_and_route_objects_with_normalized_height():
    points, anchors = data()
    objects = np.array([[.1, .1, 3.8, 15.], [.1, .1, 4.2, 15.],  # wall
                        [1.02, .3, 4.02, 15.], [1.02, .3, 4.82, 15.],  # tree
                        [2.05, .05, 3.54, 15.]])  # object on route
    low = np.array([[.15, -.2, 3.1, 15.], [1.1, -.2, 3.12, 15.]])
    original = np.vstack([points, objects, low])
    before = original.copy()
    result = reconstruct(original, anchors, .15, ReconstructionConfig(ground_mode='flat'))
    nearest_ground = np.array([3., 3., 3.02, 3.02, 3.04])
    normalized = objects[:, :3].copy()
    normalized[:, 2] = 3. + objects[:, 2] - nearest_ground
    expected = set(map(tuple, np.floor(normalized / .2).astype(int)))
    assert set(map(tuple, result['occupied_voxels'])) == expected
    assert np.array_equal(original, before)
    assert result['ground_model']['flat_z'] == pytest.approx(3.)
    assert result['ground_model']['flat_ground_threshold'] == .15


def test_flat_floor_threshold_is_inclusive_and_configurable():
    points, anchors = data()
    points[:, 2] = 0.
    anchors[:, 2, 3] = .15
    obstacles = np.array([[.1, .1, .125, 15.], [.7, .1, .126, 15.]])
    result = reconstruct(np.vstack([points, obstacles]), anchors, .15,
                         ReconstructionConfig(ground_mode='flat', flat_ground_threshold=.125))
    assert set(map(tuple, result['occupied_voxels'])) == {(3, 0, 0)}
    with pytest.raises(ValueError, match='ground_mode'):
        ReconstructionConfig(ground_mode='implicit')
    for threshold in [-.01, float('nan'), float('inf')]:
        with pytest.raises(ValueError, match='flat_ground_threshold'):
            ReconstructionConfig(flat_ground_threshold=threshold)


def test_flat_floor_decimal_threshold_does_not_make_an_artificial_obstacle():
    points, anchors = data()
    points[:, 2] = .3
    anchors[:, 2, 3] = .6
    obstacles = np.array([[.1, .1, .45, 15.], [.7, .1, .45 + 1e-8, 15.]])
    assert .45 - .3 > .15  # Floating subtraction must not defeat the inclusive boundary.
    result = reconstruct(np.vstack([points, obstacles]), anchors, .3,
                         ReconstructionConfig(ground_mode='flat'))
    assert set(map(tuple, result['occupied_voxels'])) == {(3, 0, 2)}


def test_flat_floor_is_limited_to_corridor_and_can_represent_no_observed_ground():
    points, anchors = data()
    points[:, 2] += 1.
    config = ReconstructionConfig(ground_mode='flat', corridor_radius=.6)
    result = reconstruct(points, anchors, .15, config)
    assert not result['observation_mask'].any()
    assert result['assumed_ground_mask'].any()
    assert np.array_equal(result['assumed_ground_mask'].ravel(), result['grid']['cell_valid'])
    vertices = result['ground'].reshape(-1, 3)
    distance = np.linalg.norm(vertices[:, None, :2] - anchors[None, :, :2, 3], axis=2).min(axis=1)
    assert np.all(distance <= .6 + 1e-12)
    assert np.allclose(vertices[:, 2], 3.)
    assert len(result['occupied_voxels']) > 0


def test_flat_world_persists_masks_and_assumptions_with_input_provenance(tmp_path):
    manifest = source(tmp_path, hole=True)
    output = tmp_path / 'flat'
    provenance = build(manifest, output, 1, 2, ReconstructionConfig(ground_mode='flat'))
    world = json.loads((output / 'world.json').read_text())
    trial = json.loads((output / 'trial.json').read_text())
    observed = np.load(output / 'observation_mask.npy')
    assumed = np.load(output / 'assumed_ground_mask.npy')
    floor = np.asarray(world['grid']['cell_valid']).reshape(observed.shape)
    assert np.array_equal(assumed, floor & ~observed)
    assert assumed.any() and observed.any()
    assert trial['spawn']['z'] == pytest.approx(3.02 + .01)
    assert trial['spawn']['ground_clearance_m'] == .01
    assert trial['ground_model'] == world['ground_model'] == provenance['ground_model']
    assert provenance['parameters']['ground_mode'] == 'flat'
    assert provenance['parameters']['flat_ground_threshold'] == .15
    assert any('absorbed' in value and '0.15' in value for value in trial['limitations'])
    for name in ['observation_mask.npy', 'assumed_ground_mask.npy']:
        assert name in provenance['output_hashes']
        assert hashlib.sha256((output / name).read_bytes()).hexdigest() == provenance['output_hashes'][name]


def test_flat_spawn_does_not_lift_rear_gnss_into_an_overhead_voxel(tmp_path):
    manifest = source(tmp_path)
    content = json.loads(manifest.read_text())
    points = np.load(manifest.parent / 'points.npy')
    anchors = np.load(manifest.parent / 'anchors.npy')
    points[:, 2] -= 3.148248
    anchors[:, 2, 3] -= 3.148248
    # This return occupies the .6.. .8m voxel above the rear GNSS box.
    points = np.vstack([points, [-.51, .01, .61, 15.]])
    for key, filename, array in [('points', 'points.npy', points),
                                  ('base_anchors', 'anchors.npy', anchors)]:
        path = manifest.parent / filename
        np.save(path, array)
        content[key]['sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest.write_text(json.dumps(content))
    output = tmp_path / 'flat'
    build(manifest, output, 0, 2, ReconstructionConfig(ground_mode='flat'))
    trial = json.loads((output / 'trial.json').read_text())
    world = json.loads((output / 'world.json').read_text())
    obstacle = next(v for v in world['obstacles'] if v['id'] == 'voxel_-3_0')
    assert obstacle['z0'] == pytest.approx(.6)
    model = ET.parse(output / 'trial.sdf').find(".//model[@name='icart_mini']")
    rear = model.find("link[@name='gnss_slave']")
    rear_z = float(rear.findtext('pose').split()[2])
    half_height = float(rear.findtext('collision/geometry/box/size').split()[2]) / 2
    top = trial['spawn']['z'] + rear_z + half_height
    assert top < obstacle['z0']
    assert top == pytest.approx(.571752)
    assert trial['ground_model']['flat_z'] + .04 + rear_z + half_height > obstacle['z0']
    assert rear.find('sensor[@type="contact"]') is not None
