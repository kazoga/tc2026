#!/usr/bin/env python3
"""位置補正済みの固定経路から、直線上の冗長な点だけを別保存版へ間引く。"""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil

import numpy as np

from geo_pose_converter.geo_core import LlhPoint, llh_to_enu, load_projection_config_from_yaml
from thin_route import thin_indices

POSE_FIELDS = ('latitude', 'longitude', 'heading_deg')
SPACING_M = 5.0
TOLERANCE_M = 1e-6


def read_csv(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows, source_bytes):
    ending = '\r\n' if b'\r\n' in source_bytes else '\n'
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator=ending)
        writer.writeheader()
        writer.writerows(rows)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def segment_metrics(xy, a, b):
    vector = xy[b] - xy[a]
    points = xy[a:b + 1]
    squared = float(vector @ vector)
    if squared:
        progress = (points - xy[a]) @ vector / squared
        projected = xy[a] + np.clip(progress, 0, 1)[:, None] * vector
        ordered = bool(np.all(np.diff(progress) >= -1e-12))
    else:
        projected = np.tile(xy[a], (len(points), 1))
        ordered = bool(np.all(points == xy[a]))
    deviation = float(np.linalg.norm(points - projected, axis=1).max())
    return float(np.linalg.norm(vector)), deviation, ordered


def select_rows(rows, reference, projection):
    """補正点と隣接点、向きの切替両端を必須点に加え、原本の行だけを選ぶ。"""
    labels = [row['label'] for row in rows]
    reference_labels = [row['label'] for row in reference]
    if len(labels) != len(set(labels)) or labels != reference_labels:
        raise ValueError('補正済み経路と参照経路のラベル列が一致しない')
    changed = {i for i, (a, b) in enumerate(zip(rows, reference))
               if any(a[key] != b[key] for key in POSE_FIELDS)}
    protected = {0, len(rows) - 1}
    protected.update(j for i in changed for j in (i - 1, i, i + 1) if 0 <= j < len(rows))
    anchors = set(protected)
    for i in range(1, len(rows)):
        if rows[i]['heading_deg'] != rows[i - 1]['heading_deg']:
            anchors.update((i - 1, i))
    selected = set(anchors)
    ordered_anchors = sorted(anchors)
    for a, b in zip(ordered_anchors, ordered_anchors[1:]):
        selected.update(a + i for i in thin_indices(rows[a:b + 1], SPACING_M, TOLERANCE_M))
    xy = np.array([(p.x, p.y) for p in (
        llh_to_enu(LlhPoint(float(row['latitude']), float(row['longitude']),
                            projection.origin_altitude), projection) for row in rows)])
    # 実際の保存済み投影でも検査する。直線上を折り返す区間の短絡を許さない。
    indices = sorted(selected)
    for a, b in zip(indices, indices[1:]):
        gap, deviation, ordered = segment_metrics(xy, a, b)
        if gap > SPACING_M + 1e-6 or deviation > TOLERANCE_M or not ordered:
            selected.update(range(a, b + 1))
    indices = sorted(selected)
    metrics = [segment_metrics(xy, a, b) for a, b in zip(indices, indices[1:])]
    return [rows[i] for i in indices], dict(
        source_points=len(rows), points=len(indices),
        corrected_labels=[labels[i] for i in sorted(changed)],
        protected_labels=[labels[i] for i in sorted(protected)],
        removed_labels=[label for i, label in enumerate(labels) if i not in selected],
        max_gap_m=max(m[0] for m in metrics),
        max_deviation_m=max(m[1] for m in metrics),
    )


def generate(source, reference, output):
    source, reference, output = map(lambda p: Path(p).resolve(), (source, reference, output))
    if output.exists() or output.is_relative_to(source) or output.is_relative_to(reference):
        raise ValueError('出力先は入力ディレクトリ外の新規ディレクトリを指定する')
    snapshot = json.loads((source / 'snapshot.json').read_text())
    for name, expected in snapshot['route_files_sha256'].items():
        if sha256(source / name) != expected:
            raise ValueError(f'原本のハッシュが一致しない: {name}')
    projection = load_projection_config_from_yaml(str(source / 'projection.yaml'))
    parts = [Path('fixed/part1.csv'), Path('fixed/part2.csv')]
    original = [row for part in parts for row in read_csv(source / part)]
    if original != read_csv(source / 'fixed/waypoints.csv'):
        raise ValueError('原本の分割経路と全点経路が一致しない')
    generated, files = {}, []
    for part in parts:
        rows, details = select_rows(read_csv(source / part), read_csv(reference / part), projection)
        generated[part] = rows
        files.append(dict(file=str(part), source_sha256=sha256(source / part),
                          reference_sha256=sha256(reference / part), **details))
    combined = [row for part in parts for row in generated[part]]
    protected_widths = snapshot['protected_widths']
    selected_labels = {row['label'] for row in combined}
    if not set(protected_widths) <= selected_labels:
        raise ValueError('保護された信号付近の点が不足している')
    shutil.copytree(source, output, ignore=shutil.ignore_patterns('README.md', 'CHANGELOG.txt'))
    for part in parts:
        write_csv(output / part, generated[part], (source / part).read_bytes())
    write_csv(output / 'fixed/waypoints.csv', combined, (source / 'fixed/waypoints.csv').read_bytes())
    survey = json.loads((source / 'survey.json').read_text())
    survey.update(waypoints=combined, production_activated=False,
                  parent_route_revision=survey['route_revision'], route_revision=output.name,
                  validation_state='offline_thinned_candidate_not_deployed_not_field_verified')
    write_json(output / 'survey.json', survey)
    manifest = dict(schema=1, source=os.path.relpath(source, output),
                    reference=os.path.relpath(reference, output), spacing_m=SPACING_M,
                    tolerance_m=TOLERANCE_M, preserve_heading_boundaries=True,
                    source_route_files_sha256=snapshot['route_files_sha256'], files=files)
    write_json(output / 'thinning.json', manifest)
    removed = len(original) - len(combined)
    snapshot.update(revision=output.name, parent_revision=snapshot['revision'],
                    status=survey['validation_state'], normal_waypoints=len(combined),
                    task_a_waypoints=snapshot['task_a_waypoints'] - removed,
                    selected_set_matches_route_files=False,
                    verification=dict(geometry='retained rows identical; corrected points and neighbors retained',
                                      field_run='not performed', deployment='not performed'))
    snapshot['route_files_sha256'] = {name: sha256(output / name)
                                    for name in [*snapshot['route_files_sha256'], 'thinning.json']}
    write_json(output / 'snapshot.json', snapshot)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = generate(args.source, args.reference, args.output)
    print(json.dumps(result['files'], ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
