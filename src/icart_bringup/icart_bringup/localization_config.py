"""同一経路・投影を保ったGNSS/ICP起動設定。起動前に地図座標系を検査する。"""
from pathlib import Path
from geo_pose_converter.geo_core import load_projection_config_from_yaml
from .hardware_core import geometry, read_yaml


def localization_settings(data, mode='', manifest='', backend='', rtk_primary=None):
    mode = mode or data.get('localization_mode', 'gnss')
    if mode not in ('gnss', 'icp'):
        raise ValueError('localization_mode must be gnss or icp')
    if mode == 'gnss':
        return mode, {}
    manifest = manifest or data.get('icp_map_manifest', '')
    if not manifest:
        raise ValueError('ICP走行にはicp_map_manifestが必要です')
    if not data.get('hardware_config'):
        raise ValueError('ICP走行にはセンサ取付位置のhardware_configが必要です')
    use_rtk_primary = bool(data.get('icp_rtk_primary', False)) if rtk_primary is None else bool(rtk_primary)
    parameters = icp_parameters(load_projection_config_from_yaml(data['projection_params']),
                                read_yaml(Path(data['hardware_config'])), manifest,
                                backend or data.get('icp_backend_python_path', ''),
                                rtk_primary=use_rtk_primary)
    return mode, parameters


def icp_parameters(projection, hardware, manifest, backend='', rtk_primary=False):
    """保存前のセッション内容にも適用する地図整合検査と取付変換。"""
    if not manifest:
        raise ValueError('ICP走行にはicp_map_manifestが必要です')
    from icp_localization.registration import load_manifest
    manifest = str(Path(manifest).expanduser().resolve())
    load_manifest(manifest, vars(projection))
    geo = geometry(hardware)
    mount = dict(base_imu_xyz=geo['imu'], base_imu_rpy_deg=geo['rpy_deg'],
                 antenna_xyz=geo['master'], gnss_heading_offset_deg=float(hardware['gnss']['heading_offset_deg']))
    # UM982 NavSatFix共分散はHDOPの参考換算値で、受信機の実測標準偏差ではない。
    params = dict(mount, map_manifest=manifest, gnss_seed_quality='fix_hdop', backend_python_path=backend)
    if rtk_primary:
        params['rtk_primary.enabled'] = True
    return params
