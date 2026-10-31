"""公園の記録・完成地図・走行経路をつなぐオフライン処理。"""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import shutil
import uuid

import numpy as np
import yaml


def session_files(directory):
    directory = Path(directory).expanduser().resolve()
    if directory.name == 'session.yaml':
        directory = directory.parent
    session = yaml.safe_load((directory/'session.yaml').read_text())
    if not isinstance(session, dict) or session.get('environment') not in (None, 'real') or session.get('site') not in ('inagi', 'tsukuba'):
        raise ValueError('稲城またはつくばの実機sessionを指定してください')
    for name in ('hardware.yaml', 'projection.yaml', 'station.yaml', 'um982.yaml'):
        if not (directory/name).is_file():
            raise ValueError('記録時の設定がありません: '+name)
    return directory, session


def map_inputs(bag, session):
    from icart_mapping.job import inspect_bag
    directory, _ = session_files(session)
    inspect_bag(bag)
    context = Path(str(Path(bag).expanduser().resolve())+'.context.json')
    if context.exists() and Path(json.loads(context.read_text())['session']).resolve() != directory:
        raise ValueError('選択したbagと記録時のsessionが一致しません')
    return dict(bag=str(Path(bag).resolve()), projection=str(directory/'projection.yaml'),
                hardware=str(directory/'hardware.yaml'))


def route_rows(anchors, points, spacing=5., turn_deg=25.):
    """前進採取軌跡を補間する。空き空間は候補のみ、走行CSVの回避幅は0。"""
    from scipy.spatial import cKDTree
    from route_survey.survey_core import waypoint_reason, angle
    from route_survey.surface_core import surface_width
    a = np.asarray(anchors)
    p = np.asarray(points)
    if a.ndim != 3 or a.shape[1:] != (4, 4) or len(a) < 2 or not np.isfinite(a).all():
        raise ValueError('2姿勢以上の有限な車体軌跡が必要です')
    if p.ndim != 2 or p.shape[1] != 4 or not len(p) or not np.isfinite(p).all():
        raise ValueError('有限のXYZI地図点群が必要です')
    tree = cKDTree(p[:, :2])
    samples = []
    for i in range(len(a)-1):
        delta = a[i+1, :3, 3]-a[i, :3, 3]
        distance = np.linalg.norm(delta[:2])
        if distance > 3.:
            raise ValueError('軌跡に3 mを超える欠落があります。連続した前進ログで再作成してください')
        if distance < .05:
            continue
        yaw = math.atan2(delta[1], delta[0])
        forward = a[i, :2, 0]
        if delta[:2] @ forward < -.1*distance:
            raise ValueError('後退を含む軌跡は自動ルート化できません。前進で一周したログを選んでください')
        start_yaw = math.atan2(a[i, 1, 0], a[i, 0, 0])
        end_yaw = math.atan2(a[i+1, 1, 0], a[i+1, 0, 0])
        steps = max(1, math.ceil(distance/.2))
        for f in np.arange(steps)/steps:
            samples.append((a[i, :3, 3]+f*delta, angle(start_yaw+f*angle(end_yaw-start_yaw))))
    if not samples:
        raise ValueError('移動軌跡がありません')
    samples.append((a[-1, :3, 3], math.atan2(a[-1, 1, 0], a[-1, 0, 0])))
    selected = [(samples[0][0], samples[0][1], 'start')]
    distance = 0.
    distance_anchor = samples[0][0]
    for position, yaw in samples[1:]:
        travel = np.linalg.norm((position-distance_anchor)[:2])
        if travel >= .2:
            distance += travel
            distance_anchor = position
        reason = waypoint_reason(distance, yaw, selected[-1][1], spacing, math.radians(turn_deg))
        if reason:
            if np.linalg.norm((position-selected[-1][0])[:2]) >= .3:
                selected.append((position, yaw, reason))
            distance = 0.
            distance_anchor = position
    position, yaw = samples[-1]
    if np.linalg.norm((position-selected[-1][0])[:2]) >= .3:
        selected.append((position, yaw, 'finish'))
    rows, candidates = [], []
    for position, yaw, reason in selected:
        local = p[tree.query_ball_point(position[:2], 4.5)].copy()
        local[:, :3] -= position
        c, s = math.cos(yaw), math.sin(yaw)
        local[:, :2] = local[:, :2] @ np.array([[c, -s], [s, c]])
        width = surface_width(local)
        candidates.append(dict(x=float(position[0]), y=float(position[1]), yaw=yaw, **width))
        rows.append(dict(x=float(position[0]), y=float(position[1]), yaw=yaw,
                         left_is_open=0., right_is_open=0., line_is_stop=0,
                         signal_is_stop=0, isnot_skipnum=1, reason=reason,
                         observation=width))
    rows[-1]['line_is_stop'] = 1
    return rows, candidates


def build_route(manifest, session, output, apply_widths=False):
    from icp_localization.registration import load_manifest, sha256
    from geo_pose_converter.geo_core import ProjectionConfig, load_projection_config_from_yaml
    from route_survey.storage_core import save
    source, _ = session_files(session)
    manifest = Path(manifest).expanduser().resolve()
    data = json.loads(manifest.read_text())
    projection = vars(load_projection_config_from_yaml(str(source/'projection.yaml')))
    load_manifest(manifest, projection)
    status = json.loads((manifest.parent/'status.json').read_text())
    if status.get('state') != 'complete':
        raise ValueError('保存完了の地図を指定してください')
    # 地図生成と走行で同一の取付設定を引き継ぐ。
    if (manifest.parent/'hardware.yaml').read_bytes() != (source/'hardware.yaml').read_bytes():
        raise ValueError('地図と採取sessionの取付設定が異なります')
    keyframes = manifest.parent/'work/keyframes.json'
    if keyframes.exists() and len({f['segment'] for f in json.loads(keyframes.read_text())}) != 1:
        raise ValueError('複数区間の記録です。区間間を自動接続せず、連続した一周ログを選んでください')
    anchors = np.load(manifest.parent/data['base_anchors']['path'])
    cloud = np.load(manifest.parent/data['points']['path'], mmap_mode='r')
    recorder = source/'recorder.yaml'
    parameters = yaml.safe_load(recorder.read_text()).get('route_survey', {}).get('ros__parameters', {}) if recorder.is_file() else {}
    spacing = float(parameters.get('spacing_m', 5.))
    turn = float(parameters.get('turn_deg', 25.))
    rows, candidates = route_rows(anchors, cloud, spacing, turn)
    if apply_widths:
        for row, candidate in zip(rows, candidates):
            row['left_is_open'] = float(candidate['left'])
            row['right_is_open'] = float(candidate['right'])
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False, mode=0o700)
    shutil.copytree(source, output/'session')
    (output/'session').chmod(0o700)
    for path in (output/'session').rglob('*'):
        if path.is_file():
            path.chmod(0o600)
    route = output/'route'
    save(route, rows, ProjectionConfig(**projection), np.empty((0, 3)), False,
         traces=dict(source='optimized_map', map_manifest=str(manifest)))
    review = dict(schema=1, map_manifest=str(manifest), manifest_sha256=sha256(manifest),
                  route_csv_sha256=sha256(route/'fixed/waypoints.csv'),
                  route_directory=str(route), count=len(rows), widths_applied=apply_widths,
                  review_required=True, candidates=candidates, waypoint_rules=dict(spacing_m=spacing, turn_deg=turn, minimum_turn_travel_m=1., duplicate_distance_m=.3),
                  note='回避幅候補は地図の観測から推定。未観測は0。候補採用は利用者の明示操作による。安全性・通行可能性の保証ではない。')
    review['input_hashes'] = {name: sha256(output/name) for name in (
        'session/hardware.yaml', 'session/session.yaml', 'session/station.yaml',
        'session/um982.yaml', 'route/projection.yaml', 'route/route_config.yaml', 'route/survey.json')}
    (output/'route_review.json').write_text(json.dumps(review, ensure_ascii=False, indent=2))
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 7), layout='constrained')
    sample = cloud[::max(1, len(cloud)//150000)]
    ax.scatter(sample[:, 0], sample[:, 1], s=.3, color='#aaaaaa', alpha=.25)
    xy = np.array([[r['x'], r['y']] for r in rows])
    for row in candidates:
        normal = np.array([-math.sin(row['yaw']), math.cos(row['yaw'])])
        center = np.array([row['x'], row['y']])
        line = np.array([center-normal*row['right'], center+normal*row['left']])
        ax.plot(line[:, 0], line[:, 1], color='#169d82', alpha=.45, lw=1)
    ax.plot(xy[:, 0], xy[:, 1], color='#2355ae', lw=1, label='Route (reviewed width candidates)' if apply_widths else 'Route (avoidance widths = 0)')
    ax.scatter(*xy[0], color='green', s=65, label='Start', zorder=5)
    ax.scatter(*xy[-1], color='red', marker='x', s=75, label='Finish / stop', zorder=6)
    ax.set(xlabel='East [m]', ylabel='North [m]', title='Route + observed free-space candidates')
    ax.set_aspect('equal'); ax.grid(alpha=.2); ax.legend()
    fig.savefig(output/'route_overview.png', dpi=150)
    plt.close(fig)
    return review


def validate_route_result(directory):
    from icp_localization.registration import sha256, load_manifest
    from geo_pose_converter.geo_core import load_projection_config_from_yaml
    root = Path(directory).expanduser().resolve()
    data = json.loads((root/'route_review.json').read_text())
    for name, expected in data.get('input_hashes', {}).items():
        target = (root/name).resolve()
        if not target.is_relative_to(root) or sha256(target) != expected:
            raise ValueError('確認時から走行設定が変更されています。再生成してください')
    import csv
    session_files(root/'session')
    with (root/'route/fixed/waypoints.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) < 2:
        raise ValueError('2点以上のルートが必要です')
    route = dict(directory=str(root/'route'), count=len(rows),
                 unknown_width=sum(float(r['left_is_open']) <= 0 or float(r['right_is_open']) <= 0 for r in rows))
    manifest = Path(data['map_manifest'])
    if sha256(manifest) != data['manifest_sha256'] or sha256(root/'route/fixed/waypoints.csv') != data['route_csv_sha256']:
        raise ValueError('確認時から地図またはルートが変更されています。再生成してください')
    load_manifest(manifest, vars(load_projection_config_from_yaml(str(root/'route/projection.yaml'))))
    return route, data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=['rtk', 'route', 'widths', 'check'])
    parser.add_argument('--source-result')
    parser.add_argument('--bag'); parser.add_argument('--map'); parser.add_argument('--session')
    parser.add_argument('--output-root', required=True)
    args = parser.parse_args()
    if args.operation == 'check':
        from icart_mapping.job import check_runtime
        print(json.dumps(dict(issues=check_runtime()), ensure_ascii=False), flush=True)
        return
    root = Path(args.output_root).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    output = root/(args.operation+'_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    if args.operation == 'rtk':
        from icart_mapping.rtk_report import export_report
        export_report(args.bag, output)
    elif args.operation == 'widths':
        _, data = validate_route_result(args.source_result)
        build_route(data['map_manifest'], Path(args.source_result)/'session', output, apply_widths=True)
    else:
        build_route(args.map, args.session, output)
    print(json.dumps(dict(output=str(output)), ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
