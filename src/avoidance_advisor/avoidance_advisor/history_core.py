"""自己位置でLiDAR履歴を現在の車体座標へ揃える。物体の種類は決めない。"""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class PoseSample:
    stamp: float
    x: float
    y: float
    yaw: float


def pose_at(poses, stamp, max_gap=.5):
    """前後の新鮮な姿勢を補間する。端では近い過去サンプルだけを使う。"""
    valid = [p for p in poses if all(math.isfinite(v) for v in (p.stamp, p.x, p.y, p.yaw))]
    before = [p for p in valid if p.stamp <= stamp]
    after = [p for p in valid if p.stamp >= stamp]
    if not before:
        return None
    a = max(before, key=lambda p: p.stamp)
    if stamp - a.stamp > max_gap:
        return None
    b = min(after, key=lambda p: p.stamp) if after else a
    if b.stamp == a.stamp or b.stamp - a.stamp > max_gap:
        return PoseSample(stamp, a.x, a.y, a.yaw)
    t = (stamp - a.stamp) / (b.stamp - a.stamp)
    angle = math.atan2(math.sin(b.yaw - a.yaw), math.cos(b.yaw - a.yaw))
    return PoseSample(stamp, a.x + t * (b.x-a.x), a.y + t * (b.y-a.y), a.yaw + t * angle)


def align_scan(points, past, current):
    """同一座標系の過去・現在姿勢で、過去の点を現在の車体座標へ写す。"""
    def rotation(yaw):
        return np.array([[math.cos(yaw), -math.sin(yaw)],
                         [math.sin(yaw), math.cos(yaw)]])
    world = np.asarray(points) @ rotation(past.yaw).T + [past.x, past.y]
    return (world - [current.x, current.y]) @ rotation(current.yaw)


def target_view_evidence(scans, poses, now, camera_stamps):
    """現在の近傍反射と空間的に整合し、接近中の外観が見やすい過去時点を探す。

    静的な位置対応の候補であり、物体の種類や同一性を確定しない。
    人・ロボットも静止中はこの条件を満たす。
    """
    current = pose_at(poses, now)
    recent = [(t,p) for t,p in scans if 0 <= now-t <= 1.]
    if current is None or not recent:
        return None
    stamp, points = max(recent, key=lambda item:item[0])
    old = pose_at(poses, stamp)
    if old is None:
        return None
    points = align_scan(points, old, current)
    band = points[(points[:,0]>.15)&(points[:,0]<=1.5)&(np.abs(points[:,1])<=.4)]
    if len(band)<5:
        return None
    nearest = np.percentile(band[:,0],5)
    target = np.median(band[band[:,0]<=nearest+.12],axis=0)
    candidates=[]
    for stamp in camera_stamps:
        if not 0 <= now-stamp <= 35.:
            continue
        past = pose_at(poses, stamp)
        if past is None:
            continue
        body = align_scan([target], current, past)[0]
        distance = float(np.linalg.norm(body))
        bearing = math.atan2(body[1], body[0])
        if not .9 <= distance <= 5. or abs(bearing)>.7:
            continue
        scan_stamp, scan = min(scans,key=lambda item:abs(item[0]-stamp))
        scan_pose = pose_at(poses,scan_stamp)
        if scan_pose is None or abs(scan_stamp-stamp)>.35:
            continue
        aligned = align_scan(scan,scan_pose,past)
        support = int(np.count_nonzero(np.linalg.norm(aligned-body,axis=1)<=.25))
        if support<5:
            continue
        score = abs(math.log(distance/2.2)) + abs(bearing)*.5 + (now-stamp)*.005
        candidates.append((score,dict(stamp=stamp,age_sec=now-stamp,
            target_range_m=distance,target_bearing_deg=math.degrees(bearing),
            supporting_points=support,current_target_x_m=float(target[0]),
            current_target_y_m=float(target[1]),association='static_spatial_candidate_not_identity')))
    return min(candidates,key=lambda item:item[0])[1] if candidates else None


def target_view_sequence(scans, poses, now, camera_stamps):
    """空間候補と、その約2秒前の接近画像を実測点で裏付けて選ぶ。"""
    primary = target_view_evidence(scans, poses, now, camera_stamps)
    if primary is None:
        return []
    earlier = [stamp for stamp in camera_stamps
               if 1.5 <= primary['stamp']-stamp <= 6.]
    for stamp in sorted(earlier, key=lambda stamp:abs(primary['stamp']-stamp-2.)):
        evidence = target_view_evidence(scans, poses, now, [stamp])
        if evidence is not None:
            return [evidence, primary]
    return [primary]


def build_scan_history(scans, poses, now):
    """最大4時点を現在座標に揃えた図と数値にする。未観測は静止の証拠にしない。"""
    current = pose_at(poses, now)
    if current is None:
        return None, ['scan_history=unavailable (no fresh localization)'], []
    usable = [(stamp, points) for stamp, points in scans if 0 <= now-stamp <= 12.]
    selected = []
    for age in (10., 6., 3., 0.):
        if not usable:
            break
        item = min(usable, key=lambda item: abs(now-item[0]-age))
        if all(item[0] != old[0] for old in selected):
            selected.append(item)
    panels, lines, trace = [], ['scan_history_image=scan_history.png; panels oldest to latest, CURRENT robot coordinates'], []
    for stamp, points in sorted(selected):
        past = pose_at(poses, stamp)
        if past is None:
            continue
        aligned = align_scan(points, past, current)
        finite = aligned[np.isfinite(aligned).all(axis=1)]
        # 各パネルは同じ現在の車体座標。x前方0..6m、左右各3m、1mグリッド。
        panel = np.full((390, 360, 3), 255, np.uint8)
        def pixel(x, y):
            return int(180-y*60), int(389-x*60)
        for k in range(7):
            cv2.line(panel, pixel(k, -3), pixel(k, 3), (215, 215, 215), 1)
        for k in range(-3, 4):
            cv2.line(panel, pixel(0, k), pixel(6, k), (215, 215, 215), 1)
        for x, y in finite:
            if 0 <= x <= 6 and abs(y) <= 3:
                cv2.circle(panel, pixel(x,y), 1, (0, 0, 220), -1)
        cv2.rectangle(panel, pixel(.4,.4), pixel(0,-.4), (0,0,0), 2)
        age = now-stamp
        cv2.putText(panel, f'T-{age:.1f}s, ego compensated', (4,18), cv2.FONT_HERSHEY_SIMPLEX, .43, (0,0,0), 1)
        panels.append(panel)
        front = finite[(finite[:,0]>.15) & (finite[:,0]<=1.5) & (np.abs(finite[:,1])<=.4)]
        nearest = float(np.percentile(front[:,0],5)) if len(front)>=5 else None
        row = dict(age_sec=age, points=len(finite), current_corridor_points=len(front),
                   front_x_p05_m=nearest, observer_dx_m=past.x-current.x,
                   observer_dy_m=past.y-current.y,
                   observer_yaw_change_rad=math.atan2(math.sin(past.yaw-current.yaw),math.cos(past.yaw-current.yaw)))
        trace.append(row)
        lines.append(f'scan_history age_sec={age:.2f} ego_compensated=true '
                     f'current_corridor_points={len(front)} front_x_p05_m={nearest} '
                     f'observer_dx_m={row["observer_dx_m"]:.2f} observer_dy_m={row["observer_dy_m"]:.2f} '
                     f'observer_yaw_change_rad={row["observer_yaw_change_rad"]:.2f}')
    if not panels:
        return None, ['scan_history=unavailable (no aligned scans)'], []
    lines += ['LiDAR history panels share the CURRENT robot frame; stable returns indicate '
              'static-compatible geometry, not proof of a fixed object. Stationary people/robots remain actors. '
              'Empty or occluded history is unobserved, not proof of clearance.']
    ok, png = cv2.imencode('.png', np.hstack(panels))
    return png.tobytes() if ok else None, lines, trace
