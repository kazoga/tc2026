#!/usr/bin/env python3
"""Prepare a short recorded-map world; does not start ROS or Gazebo."""
import argparse
from dataclasses import asdict
import csv
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from build_terrain_trial import child, make_robot
from prepare_fastlio_trial import add_imu
from recorded_world_core import ReconstructionConfig, grid_height, reconstruct, valid_anchors


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def write_mesh(path, triangles):
    """OBJ triangles with explicit unit normals required by the DART engine."""
    with path.open('w') as stream:
        for triangle in triangles:
            normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
            length = np.linalg.norm(normal)
            if not math.isfinite(length) or length <= 1e-12:
                raise ValueError('Degenerate or nonfinite output triangle')
            for point in triangle:
                stream.write('v ' + ' '.join(f'{value:.12g}' for value in point) + '\n')
            for _ in range(3):
                stream.write('vn ' + ' '.join(f'{value:.12g}' for value in normal / length) + '\n')
        for i in range(1, len(triangles) * 3 + 1, 3):
            stream.write('f ' + ' '.join(f'{j}//{j}' for j in range(i, i + 3)) + '\n')


def build(manifest_path, output, start_index, end_index, config=ReconstructionConfig()):
    manifest_path, output = Path(manifest_path).resolve(), Path(output).resolve()
    if output.exists():
        raise FileExistsError('Output must be a new directory: ' + str(output))
    manifest = json.loads(manifest_path.read_text())
    if manifest.get('schema') != 1 or not isinstance(manifest.get('projection'), dict):
        raise ValueError('schema=1 map manifest with projection is required')
    projection = manifest['projection']
    try:
        latitude, longitude, altitude, rotation = [float(projection[key]) for key in
            ['origin_latitude', 'origin_longitude', 'origin_altitude', 'map_yaw_offset_rad']]
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError('Complete numeric map projection is required') from error
    if (not all(math.isfinite(v) for v in [latitude, longitude, altitude, rotation])
            or abs(latitude) > 90 or abs(longitude) > 180 or abs(rotation) > 1e-12):
        raise ValueError('A finite WGS84 ENU projection with zero map yaw is required')
    if not isinstance(manifest.get('height_reference'), str) or not manifest['height_reference'].strip():
        raise ValueError('The recorded map height reference must be explicit')
    sources = {'manifest': manifest_path}
    for key in ['points', 'base_anchors']:
        item = manifest[key]
        path = (manifest_path.parent / item['path']).resolve()
        if not path.is_relative_to(manifest_path.parent) or sha256(path) != item['sha256']:
            raise ValueError('Missing or changed map input: ' + key)
        sources[key] = path
    item = manifest['source']
    hardware_path = (manifest_path.parent / item['hardware']).resolve()
    if not hardware_path.is_relative_to(manifest_path.parent) or sha256(hardware_path) != item['hardware_sha256']:
        raise ValueError('Missing or changed recorded hardware')
    sources['hardware'] = hardware_path
    hardware = yaml.safe_load(hardware_path.read_text())
    base_height = float(hardware['base_link_height_m'])
    points = np.load(sources['points'], allow_pickle=False, mmap_mode='r')
    all_anchors = valid_anchors(np.load(sources['base_anchors'], allow_pickle=False))
    if not (0 <= start_index < end_index < len(all_anchors)):
        raise ValueError('Anchor indices must satisfy 0 <= start < end < anchor count (inclusive end)')
    anchors = all_anchors[start_index:end_index + 1]
    keyframes = manifest_path.parent / 'work/keyframes.json'
    if keyframes.exists():
        frames = json.loads(keyframes.read_text())
        if len(frames) != len(all_anchors):
            raise ValueError('Keyframe and base-anchor counts differ')
        selected_frames = frames[start_index:end_index + 1]
        if len({frame['segment'] for frame in selected_frames}) != 1:
            raise ValueError('Select one continuous recording segment')
        times = np.array([frame['t'] for frame in selected_frames])
        if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
            raise ValueError('Selected anchor timestamps must increase')
        sources['keyframes'] = keyframes
    if np.max(np.linalg.norm(np.diff(anchors[:, :3, 3], axis=0), axis=1)) > 3.:
        raise ValueError('Selected route has a gap larger than three metres')
    geometry = reconstruct(points, anchors, base_height, config)
    chosen = [0]
    for i in range(1, len(anchors)):
        if np.linalg.norm(anchors[i, :2, 3] - anchors[chosen[-1], :2, 3]) >= .3:
            chosen.append(i)
    if len(chosen) < 2:
        raise ValueError('Selected anchors contain no usable movement')
    if chosen[-1] != len(anchors) - 1:
        chosen[-1] = len(anchors) - 1
    poses = anchors[chosen]
    first = poses[0]
    x, y = first[:2, 3]
    yaw = math.atan2(first[1, 0], first[0, 0])
    support_heights = []
    for bx, by in [(0., .153685), (0., -.153685), (-.25, 0.), (0., 0.)]:
        height = grid_height(geometry['grid'], x + math.cos(yaw) * bx - math.sin(yaw) * by,
                             y + math.sin(yaw) * bx + math.cos(yaw) * by)
        if height is None:
            raise ValueError('Start wheel/caster support is unobserved; select a supported start anchor')
        support_heights.append(height)
    spawn_clearance = .01 if config.ground_mode == 'flat' else .04
    spawn_z = max(support_heights) + spawn_clearance
    pitch = float(hardware['mid360']['rpy_deg'][1])
    if not math.isfinite(pitch) or abs(pitch) > 89:
        raise ValueError('Recorded MID-360 pitch is invalid')
    source_hashes = {key: dict(path=str(path), sha256=sha256(path)) for key, path in sources.items()}
    output.mkdir(parents=True)
    root = ET.Element('sdf', version='1.9')
    world = child(root, 'world', name='terrain3d_world')
    physics = child(world, 'physics', name='default', type='ignored')
    child(physics, 'max_step_size', .001)
    child(physics, 'real_time_factor', 1)
    for filename, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                           ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors'),
                           ('contact', 'Contact')]:
        plugin = child(world, 'plugin', filename='gz-sim-' + filename + '-system',
                       name='gz::sim::systems::' + name)
        if filename == 'sensors':
            child(plugin, 'render_engine', 'ogre2')
    light = child(world, 'light', name='sun', type='directional')
    child(light, 'pose', '0 0 100 0 0 0')
    child(light, 'diffuse', '1 1 1 1')
    child(light, 'direction', '-0.4 0.5 -0.8')
    meshes = []
    for name, triangles in [('terrain', geometry['ground']), ('observed_obstacles', geometry['obstacles'])]:
        if not len(triangles):
            continue
        write_mesh(output / (name + '.obj'), triangles)
        model = child(world, 'model', name=name)
        child(model, 'static', 'true')
        link = child(model, 'link', name='link')
        for kind in ['visual', 'collision']:
            part = child(link, kind, name=kind)
            child(child(child(part, 'geometry'), 'mesh'), 'uri', name + '.obj')
        meshes.append(dict(name=name, kind=name, triangles=len(triangles)))
    make_robot(world, pitch)
    world.find("model[@name='icart_mini']/pose").text = f'{x:.17g} {y:.17g} {spawn_z:.17g} 0 0 {yaw:.17g}'
    add_imu(root, pitch)
    ET.indent(root)
    ET.ElementTree(root).write(output / 'trial.sdf', encoding='utf-8', xml_declaration=True)
    with (output / 'route.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['label', 'x', 'y', 'z', 'q1', 'q2', 'q3', 'q4', 'right_is_open',
                         'left_is_open', 'line_is_stop', 'signal_is_stop', 'isnot_skipnum'])
        for i, pose in enumerate(poses):
            angle = math.atan2(pose[1, 0], pose[0, 0])
            writer.writerow([str(i), *pose[:3, 3], 0, 0, math.sin(angle / 2), math.cos(angle / 2),
                             0, 0, 0, 0, 1])
    limitations = [
        'Prototype reconstruction of recorded returns; not a precise or surveyed digital twin.',
        'Local planes and occupied voxels approximate surfaces; sub-grid curbs and thin objects are not reproduced exactly.',
        'Returns from people and vehicles remain static; point intensity is not simulated.',
        'The i-Cart mini dynamics/body and sensor heights are approximate; only LiDAR pitch comes from recorded hardware.',
        'Route avoidance widths are zero; the recorded trajectory does not certify surrounding free space.',
        'No ROS/Gazebo execution or physical-hardware validation is performed by this converter.']
    if config.ground_mode == 'flat':
        limitations.extend([
            'All floor cells are assumed flat at initial selected base-anchor Z minus recorded base height; this is not measured terrain or GNSS altitude.',
            'The floor is limited to selected-anchor corridor cells within recorded/route bounds. Observation support and assumed added floor are separate masks.',
            f'Points at or below {config.flat_ground_threshold:g} m above their nearest selected anchor ground reference are absorbed into the floor; low curbs, steps, and negative relief are not represented.',
            'Higher returns retain XY and height above that local anchor ground reference, shifted onto the common flat floor; their original absolute map Z is not retained.'])
    else:
        limitations.extend([
            'Unobserved cells have no ground mesh. Grid invalid heights are placeholders, not evidence of ground.',
            'Low returns in unsupported terrain cells remain occupied voxels and can create artificial tyre steps at small observation holes.',
            'Ground Z remains the recorded relative LiDAR-map height; it is not GNSS ellipsoid altitude.'])
    identity = hashlib.sha256(json.dumps(dict(sources=source_hashes, start=start_index,
        end=end_index, config=asdict(config)), sort_keys=True).encode()).hexdigest()
    world_data = dict(worldId='recorded-' + identity[:16], frames=dict(horizontal='WGS84 local ENU',
        projection=manifest['projection'], vertical=manifest.get('height_reference'), unit='m', up='Z', bodyForward='+X'),
        grid=geometry['grid'], trees=[], obstacles=geometry['obstacle_records'], meshes=meshes,
        limitation=limitations[0], ground_model=geometry['ground_model'],
        observation_mask='observation_mask.npy', assumed_ground_mask='assumed_ground_mask.npy')
    (output / 'world.json').write_text(json.dumps(world_data, ensure_ascii=False, allow_nan=False))
    np.save(output / 'observation_mask.npy', geometry['observation_mask'], allow_pickle=False)
    np.save(output / 'assumed_ground_mask.npy', geometry['assumed_ground_mask'], allow_pickle=False)
    route = poses[:, :2, 3].tolist()
    trial = dict(scenario='recorded_map', points=route, goal=route[-1],
                 projection=manifest['projection'], source_map_manifest=str(manifest_path),
                 source_map_manifest_sha256=source_hashes['manifest']['sha256'],
                 source_anchor_indices=[start_index + i for i in chosen],
                 start_index=start_index, end_index=end_index, end_index_inclusive=True,
                 route_length_m=float(np.linalg.norm(np.diff(poses[:, :2, 3], axis=0), axis=1).sum()),
                 robot=dict(wheel_radius=.07455, tread=.30737), mid360_pitch_deg=pitch,
                 simulation_mount=dict(lio_mount_roll_deg=0., lio_mount_pitch_deg=pitch, lio_mount_yaw_deg=0.,
                                       lio_height_m=.6, master_height_m=.7, baseline_m=.5),
                 spawn=dict(x=float(x), y=float(y), z=spawn_z, yaw=yaw,
                            ground_clearance_m=spawn_clearance),
                 ground_model=geometry['ground_model'],
                 height_reference=manifest.get('height_reference'), limitations=limitations)
    (output / 'trial.json').write_text(json.dumps(trial, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    (output / 'projection.yaml').write_text(yaml.safe_dump({'/**': {'ros__parameters': manifest['projection']}}))
    if any(sha256(sources[key]) != entry['sha256'] for key, entry in source_hashes.items()):
        raise ValueError('Input changed during reconstruction; discard this incomplete output')
    provenance = dict(schema=1, complete=True, input_hashes=source_hashes, parameters=asdict(config),
                      ground_model=geometry['ground_model'],
                      recorded_base_height_m=base_height, selection=dict(start_index=start_index,
                          end_index=end_index, end_index_inclusive=True), summary=geometry['summary'],
                      code_hashes={p.name: sha256(p) for p in [Path(__file__),
                          Path(__file__).with_name('recorded_world_core.py'),
                          Path(__file__).with_name('build_terrain_trial.py'),
                          Path(__file__).with_name('prepare_fastlio_trial.py')]},
                      output_hashes={p.name: sha256(p) for p in output.iterdir() if p.is_file()},
                      limitations=limitations)
    (output / 'reconstruction_manifest.json').write_text(json.dumps(provenance, ensure_ascii=False, indent=2) + '\n')
    return provenance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-manifest', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--start-index', required=True, type=int)
    parser.add_argument('--end-index', required=True, type=int, help='Inclusive base-anchor index')
    parser.add_argument('--ground-resolution', type=float, default=.2)
    parser.add_argument('--obstacle-voxel', type=float, default=.2)
    parser.add_argument('--corridor-radius', type=float, default=8.)
    parser.add_argument('--ground-mode', choices=['observed', 'flat'], default='observed')
    parser.add_argument('--flat-ground-threshold', type=float, default=.15,
                        help='Flat mode absorbs returns at or below this height above local anchor ground (m)')
    args = parser.parse_args()
    config = ReconstructionConfig(ground_resolution=args.ground_resolution,
                                  support_radius=args.ground_resolution,
                                  obstacle_voxel=args.obstacle_voxel, corridor_radius=args.corridor_radius,
                                  ground_mode=args.ground_mode, flat_ground_threshold=args.flat_ground_threshold)
    result = build(args.map_manifest, args.output, args.start_index, args.end_index, config)
    print(json.dumps(dict(output=str(args.output.resolve()), **result['summary']), ensure_ascii=False))


if __name__ == '__main__':
    main()
