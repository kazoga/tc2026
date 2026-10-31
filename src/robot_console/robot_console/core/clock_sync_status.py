"""Read-only clock diagnostics; never control startup, speed, or stopping."""
import json
import math
from pathlib import Path
import time


def clock_sync_status(path='/run/icart-clock/status.json', *, mono=None, boot_id=None):
    """Return (ready, reason); stale or unreadable state never implies readiness."""
    try:
        now = time.monotonic() if mono is None else mono
        boot = (Path('/proc/sys/kernel/random/boot_id').read_text().strip()
                if boot_id is None else boot_id)
        state = json.loads(Path(path).read_text())
        age = now - float(state['checked_monotonic'])
        if state.get('boot_id') != boot or not math.isfinite(age) or not 0 <= age <= 3:
            return False, '時刻同期の監視情報が更新されていません。'
        if state.get('clock_source') != 'ntp':
            return False, 'PCの時刻同期がNTP設定になっていません。'
        if state.get('status_version') != 3 or state.get('motion_gate_enabled') is not False:
            return False, '時刻監視サービスの更新が必要です。'
        reasons = []
        if state.get('clock_ready') is not True:
            reasons.append('PCのNTP同期の品質条件が未成立です。')
        if state.get('check_error') or state.get('tools_ready') is not True:
            reasons.append('時刻同期の確認処理に異常があります。')
        if state.get('link_ready') is not True:
            reasons.append('LiDAR用有線LANが未接続です。')
        elif state.get('ptp_running') is not True:
            reasons.append('LiDARへのPTP時刻配信を待っています。')
        elif state.get('packet_ready') is not True:
            reasons.append('LiDAR・IMUの時刻同期を確認できていません。')
        if reasons:
            return False, ' '.join(reasons)
        return True, ''
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return False, '時刻同期の状態を取得できません。時刻同期サービスを確認してください。'
