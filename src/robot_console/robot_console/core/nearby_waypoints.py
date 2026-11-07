"""配信ルートから再開候補を計算する。番号は配列位置（0始まり）。"""
from dataclasses import dataclass
import math
from .freshness import FreshnessLevel


@dataclass(frozen=True)
class NearbyWaypoint:
    index: int
    distance_m: float
    heading_deg: float | None
    attributes: str


def finite_xy(point):
    return all(v is not None and math.isfinite(v) for v in (point.x_m, point.y_m))


def waypoint_by_index(route, localization, index):
    """配信中の配列番号から候補を得る。距離による絞り込みはしない。"""
    if (localization.enu_freshness != FreshnessLevel.OK or not finite_xy(localization)
            or not route.frame_id or route.frame_id != localization.frame_id
            or route.geometry_version != route.route_version
            or not 0 <= index < len(route.waypoints)):
        return None
    wp = route.waypoints[index]
    if not finite_xy(wp):
        return None
    distance = math.hypot(wp.x_m - localization.x_m, wp.y_m - localization.y_m)
    # 同一座標に停止点等が並ぶため、次の異なる点から進行方向を得る。
    heading = None
    for following in route.waypoints[index + 1:]:
        if finite_xy(following) and math.hypot(following.x_m - wp.x_m, following.y_m - wp.y_m) > 0.05:
            heading = math.degrees(math.atan2(following.y_m - wp.y_m, following.x_m - wp.x_m))
            break
    flags = [name for enabled, name in ((wp.line_stop, '停止線'), (wp.signal_stop, '信号'),
                                       (wp.not_skip, '必須通過')) if enabled]
    return NearbyWaypoint(index, distance, heading, '・'.join(flags) or '通過点')


def nearby_waypoints(route, localization, radius=30.0, limit=8):
    candidates = []
    for index in range(len(route.waypoints)):
        candidate = waypoint_by_index(route, localization, index)
        if candidate is not None and candidate.distance_m <= radius:
            candidates.append(candidate)
    return sorted(candidates, key=lambda c: (c.distance_m, c.index))[:limit]


def heading_text(heading, robot_yaw):
    if heading is None:
        return '終点'
    compass = ('東', '北東', '北', '北西', '西', '南西', '南', '南東')[round(heading / 45) % 8]
    if robot_yaw is None or not math.isfinite(robot_yaw):
        return compass
    difference = (heading - robot_yaw + 180) % 360 - 180
    return f'{compass} / 車体と{abs(difference):.0f}°差'
