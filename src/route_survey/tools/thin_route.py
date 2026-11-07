"""LLH経路を距離上限と形状誤差で間引き、独立した経路ディレクトリへ保存する。

元の行だけを採用する。停止点、Eラベル、ブロック両端、回避幅が変わる両端は保持する。
通常区間はspacing_m以下、元の折れ線からの偏差はtolerance_m以下とする。
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil

import numpy as np
import yaml

from geo_pose_converter.geo_core import LlhPoint, ProjectionConfig, llh_to_enu


def coordinates(rows):
    projection = ProjectionConfig(float(rows[0]['latitude']), float(rows[0]['longitude']))
    return np.array([(p.x, p.y) for p in (
        llh_to_enu(LlhPoint(float(r['latitude']), float(r['longitude'])), projection)
        for r in rows)])


def thin_indices(rows, spacing_m=5., tolerance_m=.06):
    if not math.isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError('spacing_mは有限の正数が必要')
    if not math.isfinite(tolerance_m) or tolerance_m <= 0:
        raise ValueError('tolerance_mは有限の正数が必要')
    if len(rows) < 2:
        raise ValueError('経路は2点以上が必要')
    xy = coordinates(rows)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    if np.any(np.diff(arc) > spacing_m + 1e-6):
        raise ValueError('入力点間隔がspacing_mを超えているため、間引きだけでは処理できません')
    keep = {0, len(rows)-1}
    for i, row in enumerate(rows):
        if row['line_is_stop'] != '0' or row['signal_is_stop'] != '0' or row['label'].startswith('E'):
            keep.add(i)
        if i and any(row[k] != rows[i-1][k] for k in ('right_is_open', 'left_is_open', 'isnot_skipnum')):
            keep.update((i-1, i))
    anchors = sorted(keep)
    stack = list(zip(anchors[:-1], anchors[1:]))
    while stack:
        a, b = stack.pop()
        if b-a < 2:
            continue
        v = xy[b]-xy[a]
        denominator = float(v@v)
        u = np.clip((xy[a+1:b]-xy[a])@v/denominator, 0, 1) if denominator else np.zeros(b-a-1)
        distances = np.linalg.norm(xy[a+1:b]-(xy[a]+u[:, None]*v), axis=1)
        k = a+1+int(np.argmax(distances))
        if max(distances) > tolerance_m:
            keep.add(k)
            stack.extend(((a, k), (k, b)))
    # 間隔で加えた点でも形状誤差を満たすよう、各出力線分を再検査する。
    anchors = sorted(keep)
    for a, b in zip(anchors[:-1], anchors[1:]):
        while arc[b]-arc[a] > spacing_m + 1e-6:
            a = min(b-1, int(np.searchsorted(arc, arc[a]+spacing_m, side='right'))-1)
            keep.add(a)
    stack = list(zip(sorted(keep)[:-1], sorted(keep)[1:]))
    while stack:
        a, b = stack.pop()
        if b-a < 2:
            continue
        v = xy[b]-xy[a]
        denominator = float(v@v)
        u = np.clip((xy[a+1:b]-xy[a])@v/denominator, 0, 1) if denominator else np.zeros(b-a-1)
        distances = np.linalg.norm(xy[a+1:b]-(xy[a]+u[:, None]*v), axis=1)
        k = a+1+int(np.argmax(distances))
        if max(distances) > tolerance_m:
            keep.add(k)
            stack.extend(((a, k), (k, b)))
    return sorted(keep)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--spacing-config', type=Path, required=True)
    parser.add_argument('--projection', type=Path, required=True)
    parser.add_argument('--tolerance-m', type=float, default=.06)
    args = parser.parse_args()
    source, output = args.source.resolve(), args.output.resolve()
    if output.exists():
        raise FileExistsError('出力先は新規ディレクトリを指定してください')
    spacing = float(yaml.safe_load(args.spacing_config.read_text())['route_survey']['ros__parameters']['spacing_m'])
    # 共有する通路網を含め、入力ファイルは変更せず全CSVを別ディレクトリへ生成する。
    processed = []
    generated = {}
    for path in sorted(source.rglob('*.csv')):
        with path.open(newline='') as stream:
            reader = csv.DictReader(stream)
            fields, rows = reader.fieldnames, list(reader)
        if not fields or 'heading_deg' not in fields:
            continue
        indices = thin_indices(rows, spacing, args.tolerance_m)
        relative = path.relative_to(source)
        generated[relative] = (fields, [rows[i] for i in indices])
        processed.append(dict(file=str(relative), source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                              original_points=len(rows), points=len(indices)))
    shutil.copytree(source, output, ignore=shutil.ignore_patterns('README.md'))
    shutil.copyfile(args.projection, output/'projection.yaml')
    for relative, (fields, rows) in generated.items():
        with (output/relative).open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fields)
            writer.writeheader()
            writer.writerows(rows)
    (output/'thinning.json').write_text(json.dumps(dict(spacing_m=spacing, tolerance_m=args.tolerance_m,
        field_verified=False, files=processed), ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(processed, ensure_ascii=False))


if __name__ == '__main__':
    main()
