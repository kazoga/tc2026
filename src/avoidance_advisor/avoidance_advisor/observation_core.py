"""層画像と層数値の観測時刻を検査する。ROS通信は扱わない。"""

import math


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def observed_ranges(layers):
    """点を観測した各層について、元の観測時刻範囲を返す。"""
    return [(stamp_seconds(layer.observation_start_stamp),
             stamp_seconds(layer.observation_end_stamp))
            for layer in layers.layers if layer.point_count > 0]


def layer_observation_error(observation, now, max_age=1.0):
    """同一配信内の画像・数値と、全寄与観測の鮮度を検査する。"""
    if observation is None or not math.isfinite(now):
        return 'missing_or_stale_observation'
    layers, image = observation.layers, observation.image
    ranges = observed_ranges(layers)
    if (not ranges or layers.header.frame_id != 'base_link'
            or image.header.frame_id != layers.header.frame_id
            or image.header.stamp != layers.header.stamp):
        return 'missing_or_stale_observation'
    header = stamp_seconds(layers.header.stamp)
    if not 0.0 < header <= now + .2 or now - header > max_age:
        return 'missing_or_stale_observation'
    for start, end in ranges:
        if (not 0.0 < start <= end <= now + .2
                or end > header + 1e-9 or now - start > max_age):
            return 'missing_or_stale_observation'
    return ''
