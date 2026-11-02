#!/usr/bin/env python3
"""保存した投影と経路CSVから、明示された横断禁止区間だけ左右幅を0にする.

区間のAI推定値や座標は再推定しない。投影・丸め誤差条件・幾何ハッシュが一致し、
区間境界から誤差上限以上離れた経路だけを扱う。元の採取時刻は復元しない。
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from geo_pose_converter.geo_core import (
    LlhPoint, ProjectionConfig, heading_deg_to_yaw_enu_rad, llh_to_enu,
)

WIDTH_FIELDS = ('left_is_open', 'right_is_open')


def geometry_digest(rows: list[dict]) -> str:
    """幅以外の全列を順序付きで照合する."""
    geometry = [{key: value for key, value in row.items() if key not in WIDTH_FIELDS}
                for row in rows]
    return hashlib.sha256(json.dumps(geometry, sort_keys=True,
                                    separators=(',', ':')).encode()).hexdigest()


def reconstruct_geometry(rows: list[dict], metadata: dict) -> list[dict]:
    """記録済み投影で水平位置・方位・累積弧長を復元する."""
    if metadata.get('schema') != 1 or geometry_digest(rows) != metadata['geometry_sha256']:
        raise ValueError('対象の経路幾何・属性が保存済み条件と一致しない')
    error = 2 * max(0, len(rows) - 1) * metadata['position_error_bound_m']
    if error >= metadata['arc_guard_m']:
        raise ValueError('累積丸め誤差が境界判定の余裕を超える')
    projection = ProjectionConfig(**metadata['projection'])
    geometry = []
    distance = 0.
    for row in rows:
        point = llh_to_enu(LlhPoint(float(row['latitude']), float(row['longitude']),
                                   projection.origin_altitude), projection)
        if geometry:
            previous = geometry[-1]
            distance += math.hypot(point.x - previous['x'], point.y - previous['y'])
        geometry.append(dict(label=row['label'], x=point.x, y=point.y,
                             yaw=heading_deg_to_yaw_enu_rad(float(row['heading_deg'])),
                             distance_from_start_m=distance))
    return geometry


def enforce_crossings(rows: list[dict], geometry: list[dict], regions: list[dict],
                      guard_m: float) -> list[dict]:
    """境界所属を確認できたcrossingの幅だけを0にし、他の値は保持する."""
    result = [dict(row) for row in rows]
    if len(rows) != len(geometry):
        raise ValueError('経路と復元座標の点数が一致しない')
    for region in regions:
        sides = [side for side in ('left', 'right') if region[f'{side}_type'] == 'crossing']
        if not sides:
            continue
        start, end = float(region['start_m']), float(region['end_m'])
        for row, point in zip(result, geometry):
            distance = point['distance_from_start_m']
            if min(abs(distance - start), abs(distance - end)) <= guard_m:
                raise ValueError('丸め誤差内の横断境界にwaypointがあり、所属を確定できない')
            if start <= distance < end:
                for side in sides:
                    key = f'{side}_is_open'
                    if float(row[key]) != 0.:
                        row[key] = '0.0'
    return result


def main() -> None:
    """別CSVと、既存描画ツールに渡せる復元ENUを出力する."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route', type=Path, required=True)
    parser.add_argument('--regions', type=Path, required=True)
    parser.add_argument('--metadata', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--geometry-output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.resolve() == args.route.resolve():
        raise ValueError('入力CSVを直接上書きしない。別出力を確認してから採用する')
    metadata = json.loads(args.metadata.read_text())
    if hashlib.sha256(args.regions.read_bytes()).hexdigest() != metadata['regions_sha256']:
        raise ValueError('AI区間定義が保存済み条件と一致しない')
    with args.route.open(newline='') as handle:
        rows = list(csv.DictReader(handle))
    with args.regions.open(newline='') as handle:
        regions = list(csv.DictReader(handle))
    geometry = reconstruct_geometry(rows, metadata)
    result = enforce_crossings(rows, geometry, regions, metadata['arc_guard_m'])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(result)
    args.geometry_output.parent.mkdir(parents=True, exist_ok=True)
    args.geometry_output.write_text(json.dumps(geometry, ensure_ascii=False, indent=2) + '\n')
    print(f'横断禁止を適用: {sum(a != b for a, b in zip(rows, result))}点')


if __name__ == '__main__':
    main()
