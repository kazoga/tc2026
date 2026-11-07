"""地図の車体軌跡へ受信品質だけを対応付ける ROS 非依存処理.

測位誤差や sigma は推定しない。STATE_UNKNOWN=0 は受信済みの値であり、
観測の欠落・時間対応の失敗・空間範囲外とは別に保持する。
"""
from __future__ import annotations

from collections import Counter
import copy
import hashlib
import json
import math
from pathlib import Path

import numpy as np


STATE_NAMES = {0: 'UNKNOWN', 1: 'STANDALONE', 2: 'DGPS', 3: 'RTK_FLOAT', 4: 'RTK_FIX'}
PROJECTION_KEYS = ('origin_latitude', 'origin_longitude', 'origin_altitude',
                   'map_yaw_offset_rad', 'map_frame_id', 'datum')
QUALITY_FIELDS = ('rtk_state', 'num_satellites', 'hdop', 'heading_deg',
                  'heading_stddev_deg', 'baseline_length_m', 'correction_age_s')
TIME_EPSILON_S = 1e-6
DISTANCE_TIE_M = 1e-9


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def _positive(value, name: str) -> float:
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(name + ' は有限の正数が必要')
    return value


def _projection(value: dict) -> dict:
    if not isinstance(value, dict):
        raise ValueError('projection は辞書が必要')
    result = dict(origin_altitude=0., map_yaw_offset_rad=0., map_frame_id='map',
                  datum='WGS84', earth_frame_id='earth', projection_id='default')
    result.update(value)
    for key in PROJECTION_KEYS[:4]:
        if key not in result or not math.isfinite(float(result[key])):
            raise ValueError('有限の投影値が必要: ' + key)
        result[key] = float(result[key])
    if not -90 <= result['origin_latitude'] <= 90 or not -180 <= result['origin_longitude'] <= 180:
        raise ValueError('投影原点が緯度経度の範囲外')
    if any(not isinstance(result[k], str) or not result[k] for k in PROJECTION_KEYS[4:]):
        raise ValueError('投影の座標系名が未設定')
    return result


def _quality(row: np.ndarray) -> dict:
    raw = {key: float(value) if math.isfinite(float(value)) else None
           for key, value in zip(QUALITY_FIELDS, row[1:8])}
    state = raw['rtk_state']
    if state is None or state != int(state) or int(state) not in STATE_NAMES:
        return dict(availability='gap', reason='invalid_receiver_state', raw_quality=raw,
                    **{key: None for key in QUALITY_FIELDS if key != 'baseline_length_m'},
                    rtk_state_name=None)
    satellites = raw['num_satellites']
    satellites = (int(satellites) if satellites is not None and satellites == int(satellites)
                  and 0 <= satellites <= 255 else None)
    hdop = raw['hdop'] if raw['hdop'] is not None and raw['hdop'] > 0 else None
    age = raw['correction_age_s'] if raw['correction_age_s'] is not None and raw['correction_age_s'] >= 0 else None
    heading_sigma = raw['heading_stddev_deg']
    heading_sigma = heading_sigma if heading_sigma is not None and heading_sigma > 0 else None
    heading = raw['heading_deg'] if heading_sigma is not None else None
    return dict(availability='observed', reason='recorded_status', rtk_state=int(state),
                rtk_state_name=STATE_NAMES[int(state)], num_satellites=satellites, hdop=hdop,
                correction_age_s=age, heading_deg=heading, heading_stddev_deg=heading_sigma,
                raw_quality=raw)


def _missing(availability: str, reason: str) -> dict:
    return dict(availability=availability, reason=reason, rtk_state=None,
                rtk_state_name=None, num_satellites=None, hdop=None,
                correction_age_s=None, heading_deg=None, heading_stddev_deg=None,
                raw_quality=None, source_stamp_s=None, source_status_index=None,
                time_delta_s=None)


def _rank(sample: dict) -> tuple:
    # 同じ位置・時刻の複数記録では、不明や低い受信状態を優先する。
    return (0 if sample['availability'] != 'observed' else 1,
            sample.get('rtk_state') if sample.get('rtk_state') is not None else -1,
            sample.get('segment', 0), sample.get('keyframe_id', 0),
            sample.get('source_status_index') or 0)


def build_profile(manifest_path: Path, *, max_time_delta_s: float = .2,
                  coverage_radius_m: float = 1.) -> dict:
    """各 anchor と同じ id の keyframe へ最近傍の品質を対応付ける.

時間・空間とも補間しない。観測時刻は所属 segment の keyframe 時間範囲内に
限定し、異なる segment の時間範囲が重なる時刻は曖昧な対応として gap にする。
"""
    tolerance = _positive(max_time_delta_s, 'max_time_delta_s')
    radius = _positive(coverage_radius_m, 'coverage_radius_m')
    manifest_path = Path(manifest_path).expanduser().resolve()
    manifest = json.loads(manifest_path.read_text())
    if manifest.get('schema') != 1:
        raise ValueError('map_manifest schema=1 が必要')
    projection = _projection(manifest.get('projection'))
    anchor_entry = manifest.get('base_anchors', {})
    if not anchor_entry.get('path') or not anchor_entry.get('sha256'):
        raise ValueError('base_anchors の path と sha256 が必要')
    paths = dict(map_manifest=manifest_path,
                 base_anchors=(manifest_path.parent / anchor_entry['path']).resolve(),
                 keyframes=manifest_path.parent / 'work/keyframes.json',
                 observations=manifest_path.parent / 'work/obs_0.npz')
    hashes = {key: sha256(path) for key, path in paths.items()}
    if hashes['base_anchors'] != anchor_entry['sha256']:
        raise ValueError('base_anchors hash mismatch')
    anchors = np.load(paths['base_anchors'], allow_pickle=False)
    frames = json.loads(paths['keyframes'].read_text())
    if (not isinstance(frames, list) or not frames or anchors.shape != (len(frames), 4, 4)
            or not np.isfinite(anchors).all()
            or not np.allclose(anchors[:, 3, :], [0, 0, 0, 1], atol=1e-8, rtol=0)):
        raise ValueError('有限の base_anchors と同数の keyframes が必要')
    rotations = anchors[:, :3, :3]
    if (not np.allclose(rotations @ rotations.transpose(0, 2, 1), np.eye(3), atol=1e-5, rtol=0)
            or not np.allclose(np.linalg.det(rotations), 1., atol=1e-5, rtol=0)):
        raise ValueError('base_anchors の回転行列が不正')
    ranges = {}
    for i, frame in enumerate(frames):
        if frame.get('id') != i or type(frame.get('id')) is not int or type(frame.get('segment')) is not int:
            raise ValueError('keyframe id は anchor の行番号、segment は整数が必要')
        stamp = float(frame['t'])
        if not math.isfinite(stamp):
            raise ValueError('keyframe 時刻が有限値ではない')
        sid = frame['segment']
        if sid in ranges and stamp <= ranges[sid][1]:
            raise ValueError('segment 内の keyframe 時刻は単調増加が必要')
        ranges[sid] = (ranges.get(sid, (stamp, stamp))[0], stamp)
    with np.load(paths['observations'], allow_pickle=False) as observations:
        status = np.asarray(observations['status'], dtype=float)
    if not status.size:
        status = np.empty((0, 9))
    if status.ndim != 2 or status.shape[1] != 9:
        raise ValueError('obs_0.npz status は extract.py の N×9 形式が必要')
    valid_times = np.isfinite(status[:, 0])
    samples = []
    for i, (frame, anchor) in enumerate(zip(frames, anchors)):
        stamp, sid = float(frame['t']), frame['segment']
        lo, hi = ranges[sid]
        sample = dict(keyframe_id=i, segment=sid, keyframe_stamp_s=stamp,
                      x=float(anchor[0, 3]), y=float(anchor[1, 3]), z=float(anchor[2, 3]),
                      yaw_rad=math.atan2(anchor[1, 0], anchor[0, 0]))
        ambiguous = any(other != sid and a <= stamp <= b for other, (a, b) in ranges.items())
        candidates = np.flatnonzero(valid_times & (status[:, 0] >= lo) & (status[:, 0] <= hi))
        if ambiguous:
            sample.update(_missing('gap', 'overlapping_segment_time'))
        elif not len(candidates):
            sample.update(_missing('gap', 'no_status_in_segment'))
        else:
            delta = np.abs(status[candidates, 0] - stamp)
            minimum = float(delta.min())
            if minimum > tolerance + TIME_EPSILON_S:
                sample.update(_missing('gap', 'status_time_gap'))
            else:
                tied = candidates[np.abs(delta - minimum) <= TIME_EPSILON_S]
                if any(other != sid and a <= status[j, 0] <= b
                       for j in tied for other, (a, b) in ranges.items()):
                    sample.update(_missing('gap', 'overlapping_status_segment_time'))
                else:
                    qualities = [dict(_quality(status[j]), source_stamp_s=float(status[j, 0]),
                                      source_status_index=int(j), time_delta_s=float(status[j, 0] - stamp))
                                 for j in tied]
                    sample.update(min(qualities, key=_rank))
        samples.append(sample)
    profile = dict(schema=1, kind='recorded_gnss_quality', projection=projection,
        state_enum={str(k): 'STATE_' + v for k, v in STATE_NAMES.items()},
        parameters=dict(max_time_delta_s=tolerance, coverage_radius_m=radius,
                        time_epsilon_s=TIME_EPSILON_S, distance_tie_m=DISTANCE_TIE_M),
        selection=dict(temporal='nearest status inside keyframe segment; no interpolation or extrapolation',
                       spatial='nearest anchor inside radius, including gap anchors; no interpolation',
                       ties='gap before observed, then lower rtk_state, segment, keyframe id, status index'),
        provenance=dict(sources={key: dict(path=str(path), sha256=hashes[key]) for key, path in paths.items()},
                        bag=manifest.get('source', {}).get('bag'),
                        height_reference=manifest.get('height_reference'),
                        map_points=copy.deepcopy(manifest.get('points')),
                        error_sigma_estimated=False, baseline_applied_to_simulator=False),
        summary=dict(keyframes=len(samples), status_rows=len(status),
                     invalid_status_timestamps=int(np.count_nonzero(~valid_times)),
                     availability=dict(Counter(s['availability'] for s in samples))),
        samples=samples)
    # 構築結果にも読込時と同じ契約検査を適用する。
    RecordedGnssProfile(profile)
    return profile


class RecordedGnssProfile:
    """空間範囲と欠測を維持した、決定的な受信品質の参照表."""

    def __init__(self, data: dict, *, expected_projection: dict | None = None):
        self.data = copy.deepcopy(data)
        json.dumps(self.data, allow_nan=False)
        if data.get('schema') != 1 or data.get('kind') != 'recorded_gnss_quality':
            raise ValueError('recorded_gnss_quality schema=1 が必要')
        self.projection = _projection(data.get('projection'))
        if expected_projection is not None:
            expected = _projection(expected_projection)
            for key in PROJECTION_KEYS:
                a, b = self.projection[key], expected[key]
                equal = abs(a-b) <= 1e-10 if isinstance(a, (int, float)) else a == b
                if not equal:
                    raise ValueError('GNSS profile projection mismatch: ' + key)
        self.radius = _positive(data['parameters']['coverage_radius_m'], 'coverage_radius_m')
        _positive(data['parameters']['max_time_delta_s'], 'max_time_delta_s')
        self.samples = self.data['samples']
        if not isinstance(self.samples, list):
            raise ValueError('samples はリストが必要')
        for sample in self.samples:
            if not all(math.isfinite(float(sample[k])) for k in ('x', 'y', 'z', 'yaw_rad')):
                raise ValueError('sample の位置と方位が有限値ではない')
            availability = sample.get('availability')
            if availability not in ('observed', 'gap'):
                raise ValueError('保存 sample の availability は observed/gap が必要')
            state = sample.get('rtk_state')
            if availability == 'observed' and (type(state) is not int or state not in STATE_NAMES):
                raise ValueError('observed sample の受信状態が不正')
            if availability == 'gap' and state is not None:
                raise ValueError('gap sample に受信状態を設定できない')
            if any(type(sample.get(key)) is not int for key in ('keyframe_id', 'segment')):
                raise ValueError('sample の keyframe_id/segment は整数が必要')
            for key in ('num_satellites', 'hdop', 'correction_age_s', 'heading_deg', 'heading_stddev_deg'):
                value = sample.get(key)
                if value is not None and (isinstance(value, bool) or not isinstance(value, (int, float))):
                    raise ValueError('品質は数値または null が必要: ' + key)
            satellites = sample.get('num_satellites')
            if satellites is not None and (type(satellites) is not int or not 0 <= satellites <= 255):
                raise ValueError('衛星数が不正')
            for key in ('hdop', 'heading_stddev_deg'):
                if sample.get(key) is not None and sample[key] <= 0:
                    raise ValueError(key + ' の欠測は null が必要')
            if sample.get('correction_age_s') is not None and sample['correction_age_s'] < 0:
                raise ValueError('補正齢の欠測は null が必要')
        self.xy = np.array([[s['x'], s['y']] for s in self.samples], dtype=float).reshape(-1, 2)

    @classmethod
    def load(cls, path: Path, *, expected_projection: dict | None = None):
        return cls(json.loads(Path(path).read_text()), expected_projection=expected_projection)

    def sample(self, x: float, y: float) -> dict:
        """範囲外は unknown、時間対応なしは gap、受信状態0は observed で返す."""
        if not all(math.isfinite(float(v)) for v in (x, y)):
            raise ValueError('参照位置が有限値ではない')
        if not len(self.samples):
            return dict(_missing('unknown', 'empty_profile'), distance_m=None)
        with np.errstate(over='ignore', invalid='ignore'):
            distances = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        nearest = float(distances.min())
        if nearest > self.radius:
            return dict(_missing('unknown', 'outside_coverage'),
                        distance_m=nearest if math.isfinite(nearest) else None)
        tied = np.flatnonzero(np.abs(distances - nearest) <= DISTANCE_TIE_M)
        selected = min((self.samples[i] for i in tied), key=_rank)
        return dict(copy.deepcopy(selected), distance_m=nearest)
