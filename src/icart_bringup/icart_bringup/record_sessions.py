"""記録・保存経路の実機設定を準備する。ROS起動や機器操作は行わない。"""
from copy import deepcopy
import math
from pathlib import Path
import shutil

from .gnss_config import resolve_selection
from .hardware_core import build_real_session, geometry, read_yaml, with_antenna_ground_height
from .localization_config import icp_parameters
from .record_paths import create_record_directory, resolve_record_root
from .recorded_route import inspect_recorded_route


def _save(prepared, root):
    """検査完了後に日時別の保存先を確保し、書込失敗時は今回分だけ除去する。"""
    directory = create_record_directory(root)
    try:
        prepared.write(directory/'session')
    except BaseException:
        shutil.rmtree(directory)
        raise
    return directory/'session/session.yaml'


def prepare_survey_session(shares, *, site, station='地域の既定局', output_root='auto',
                           ntrip_config='', master_height_ground_m='', localization_mode='gnss'):
    """GNSS/LIO記録用。全設定を検査してから新規sessionを保存する。"""
    if localization_mode != 'gnss':
        raise ValueError('ログ記録では既存地図を照合しません。localization_mode=gnssを指定してください')
    catalog = read_yaml(shares[0]/'params/rtk_stations.yaml')
    site, station = resolve_selection(catalog, site, station)
    custom = read_yaml(Path(ntrip_config).expanduser()) if station == 'custom' and ntrip_config else None
    hardware = read_yaml(shares[0]/'params/hardware.yaml')
    if str(master_height_ground_m).strip():
        hardware = with_antenna_ground_height(hardware, float(master_height_ground_m))
    prepared = build_real_session(*shares, site, hardware=hardware, station=station, custom=custom)
    prepared.documents['session.yaml']['localization_mode'] = 'gnss'
    return _save(prepared, resolve_record_root(site, output_root))


def with_run_mount(config, master_forward_m=''):
    """今回の走行用取付値を検査し、採取原本を変更せずコピーへ反映する。"""
    hardware = deepcopy(config)
    if str(master_forward_m).strip():
        forward = float(master_forward_m)
        if not math.isfinite(forward):
            raise ValueError('主アンテナ前後位置は有限値で指定してください')
        hardware['gnss']['master_forward_m'] = forward
    geometry(hardware)
    return hardware


def prepare_recorded_session(shares, *, route_directory, output_root='auto',
                             master_forward_m='',
                             localization_mode='gnss', icp_map_manifest='', icp_backend_python_path='',
                             rtk_primary=False, task_a_enabled=False):
    """保存経路・地図・取付の整合を確認して自律走行用sessionを保存する。"""
    if not str(route_directory).strip():
        raise ValueError('起動・設定で記録ルートを選択してください')
    if localization_mode not in ('gnss', 'icp'):
        raise ValueError('localization_mode must be gnss or icp')
    route = inspect_recorded_route(route_directory)
    use_task_a = str(task_a_enabled).lower() == 'true' if isinstance(task_a_enabled, str) else bool(task_a_enabled)
    use_rtk_primary = str(rtk_primary).lower() == 'true' if isinstance(rtk_primary, str) else bool(rtk_primary)
    if use_task_a:
        if not route['task_a_available']:
            raise ValueError('選択した記録ルートには課題Aの経路設定がありません')
        if localization_mode != 'icp' or not use_rtk_primary:
            raise ValueError('課題Aは自己位置をICP＋RTKに設定してください')
    source = Path(route['session']).parent
    custom = None
    if route['station'] == 'custom':
        parameters = read_yaml(source/'um982.yaml')['/rtk_gps/rtk_gps_um982_node']['ros__parameters']
        custom = {key: parameters['ntrip.'+key] for key in ('host', 'port', 'mountpoint', 'user', 'password')}
    hardware = with_run_mount(read_yaml(source/'hardware.yaml'), master_forward_m)
    prepared = build_real_session(*shares, route['site'], hardware=hardware, station=route['station'],
                                  custom=custom, route_directory=Path(route['directory']),
                                  task_a_enabled=use_task_a)
    session = prepared.documents['session.yaml']
    session['localization_mode'] = localization_mode
    if localization_mode == 'icp':
        parameters = icp_parameters(prepared.projection, hardware, icp_map_manifest, icp_backend_python_path,
                                    rtk_primary=use_rtk_primary)
        session['icp_map_manifest'] = parameters['map_manifest']
        session['icp_rtk_primary'] = use_rtk_primary
        if icp_backend_python_path:
            session['icp_backend_python_path'] = str(Path(icp_backend_python_path).expanduser().resolve())
    return _save(prepared, resolve_record_root(route['site'], output_root, running=True))
