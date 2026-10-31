"""開始前のICP確認。推定器自体の起動・停止や走行中の制御は変更しない。"""
import math


def icp_ready(status):
    age = status.get('map_correction_age_s')
    return (status.get('connected') is True and status.get('has_pose') is True
            and status.get('state') == 'ICP_TRACKING'
            and isinstance(age, (int, float)) and math.isfinite(age) and 0 <= age <= .5)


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
