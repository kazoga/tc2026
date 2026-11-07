"""Gazeboの取付記録を実機と共通の幾何計算へ渡す。接続設定は生成しない。"""
import math

from .hardware_core import geometry


def sensor_documents(mount: dict) -> tuple[dict, dict, dict]:
    """icart_miniのモデル原点を基準に取付設定・幾何・融合設定を返す。"""
    if not isinstance(mount, dict):
        raise ValueError('simulation_mount はmappingが必要')
    defaults = dict(lio_forward_m=0., lio_left_m=0., lio_height_m=.6,
                    lio_mount_roll_deg=0., lio_mount_pitch_deg=0., lio_mount_yaw_deg=0.,
                    master_forward_m=0., master_left_m=0., master_height_m=.7,
                    baseline_m=.5, gnss_heading_offset_deg=180.)
    try:
        values = {key: float(mount.get(key, default)) for key, default in defaults.items()}
    except (ValueError, TypeError) as error:
        raise ValueError('模擬取付設定は有限値が必要') from error
    if not all(math.isfinite(value) for value in values.values()):
        raise ValueError('模擬取付設定は有限値が必要')
    # GNSS simulatorの現モデルは主アンテナ位置と後方向headingを固定している。
    for key, expected in [('master_forward_m', 0.), ('master_left_m', 0.),
                          ('master_height_m', .7), ('gnss_heading_offset_deg', 180.)]:
        if not math.isclose(values[key], expected, rel_tol=0., abs_tol=1e-10):
            raise ValueError('simulation_mount が現GNSS simulatorの取付と異なる: '+key)
    hardware = dict(simulation_only=True, base_link_height_m=0.,
        base_frame='icart_mini model origin',
        mid360=dict(xyz=[values['lio_'+axis] for axis in ['forward_m', 'left_m', 'height_m']],
                    rpy_deg=[values['lio_mount_'+axis+'_deg'] for axis in ['roll', 'pitch', 'yaw']],
                    lidar_in_imu_xyz=[0., 0., 0.]),
        gnss=dict(master_above_lidar_m=values['master_height_m']-values['lio_height_m'],
                  master_forward_m=values['master_forward_m'], master_left_m=values['master_left_m'],
                  slave_behind_master_m=values['baseline_m'],
                  heading_offset_deg=values['gnss_heading_offset_deg']),
        urg=dict(xyz=[.075, 0., .3], rpy_deg=[0., 0., 0.]))
    geo = geometry(hardware)
    fusion = {'gnss_heading_offset_deg': values['gnss_heading_offset_deg'],
              'baseline.initial_m': geo['baseline_m']}
    for prefix, position in [('lio', geo['imu']), ('master', geo['master'])]:
        fusion.update({prefix+'_'+axis: float(value) for axis, value in
                       zip(['forward_m', 'left_m', 'height_m'], position)})
    fusion.update({'lio_mount_'+axis+'_deg': float(value) for axis, value in
                   zip(['roll', 'pitch', 'yaw'], geo['rpy_deg'])})
    return hardware, geo, fusion


def validate_simulation_hardware(mount: dict, hardware: dict) -> None:
    """実機の取付設定を模擬センサへ誤って流用することを起動前に検出する。"""
    expected, expected_geo, _ = sensor_documents(mount)
    actual = geometry(hardware)
    for key in ['lidar', 'imu', 'master', 'slave', 'rpy_deg']:
        if any(not math.isclose(float(a), float(b), rel_tol=0., abs_tol=1e-10)
               for a, b in zip(actual[key], expected_geo[key])):
            raise ValueError('hardware_config と simulation_mount の取付が一致しない: '+key)
    if not math.isclose(float(hardware['gnss']['heading_offset_deg']),
                        expected['gnss']['heading_offset_deg'], rel_tol=0., abs_tol=1e-10):
        raise ValueError('hardware_config と simulation_mount の方位補正が一致しない')
