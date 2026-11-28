"""開始前のICP確認。推定器自体の起動・停止や走行中の制御は変更しない。"""
import math


def icp_ready(status):
    if status.get('connected') is not True or status.get('has_pose') is not True:
        return False
    state = status.get('state')
    if state == 'ICP_TRACKING':
        age = status.get('map_correction_age_s')
        return isinstance(age, (int, float)) and math.isfinite(age) and 0 <= age <= .5
    if state == 'RTK_TRACKING':
        age = status.get('rtk_age_s')
        return isinstance(age, (int, float)) and math.isfinite(age) and 0 <= age <= .5
    return False


def requires_icp(launch_profiles, status):
    """起動中の方式を優先し、GUI外のICPは最後に受信した診断も根拠にする。"""
    from robot_console.utils import NodeLaunchStatus
    active = (NodeLaunchStatus.STARTING, NodeLaunchStatus.RUNNING)
    state = launch_profiles.get('icart_icp_route')
    if state is not None and state.status in active:
        return True
    if any(launch_profiles.get(pid) is not None and launch_profiles[pid].status in active
           for pid in ('icart_real_survey', 'icart_recorded_route')):
        return False
    return bool(status.get('state'))
