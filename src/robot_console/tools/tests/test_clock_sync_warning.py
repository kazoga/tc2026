import json
import pytest
from robot_console.core.clock_sync_status import clock_sync_status


def state(**changes):
    value = dict(ready=True, status_version=3, motion_gate_enabled=False,
                 clock_source='ntp', boot_id='a', checked_monotonic=9,
                 clock_ready=True, link_ready=True, tools_ready=True,
                 ptp_running=True, packet_ready=True)
    value.update(changes)
    return value


@pytest.mark.parametrize('change,expected', [
    ({'link_ready': False}, '有線LANが未接続'),
    ({'clock_ready': False}, 'NTP同期の品質条件が未成立'),
    ({'ptp_running': False}, 'PTP時刻配信を待って'),
    ({'packet_ready': False}, 'LiDAR・IMUの時刻同期を確認できていません'),
    ({'tools_ready': False}, '確認処理に異常'),
    ({'check_error': 'failed'}, '確認処理に異常'),
    ({'status_version': 2}, 'サービスの更新が必要'),
    ({'motion_gate_enabled': True}, 'サービスの更新が必要'),
])
def test_warning_reports_diagnostic_failure(tmp_path, change, expected):
    path = tmp_path/'status.json'
    path.write_text(json.dumps(state(**change)))
    ready, reason = clock_sync_status(path, mono=10, boot_id='a')
    assert not ready and expected in reason


def test_ntp_and_link_failures_are_both_visible(tmp_path):
    path = tmp_path/'status.json'
    path.write_text(json.dumps(state(clock_ready=False, link_ready=False)))
    ready, reason = clock_sync_status(path, mono=10, boot_id='a')
    assert not ready and 'NTP同期の品質条件が未成立' in reason and '有線LANが未接続' in reason


def test_diagnostic_readiness_requires_valid_fresh_status(tmp_path):
    path = tmp_path/'status.json'
    assert not clock_sync_status(path, mono=10, boot_id='a')[0]
    path.write_text(json.dumps(state()))
    assert clock_sync_status(path, mono=10, boot_id='a') == (True, '')
    for change in [dict(checked_monotonic=6), dict(checked_monotonic=11), dict(boot_id='b'),
                   dict(clock_source='gnss'), dict(checked_monotonic=float('nan'))]:
        path.write_text(json.dumps(state(**change)))
        assert not clock_sync_status(path, mono=10, boot_id='a')[0]
    for invalid in ['null', '[]', '{broken']:
        path.write_text(invalid)
        assert not clock_sync_status(path, mono=10, boot_id='a')[0]


def test_warning_loss_recovery_never_tells_user_to_wait_or_restart():
    from PyQt5 import QtWidgets
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    from robot_console.ui_qt.widgets.clock_sync_warning import ClockSyncWarning
    reading = [False, 'NTP未同期']
    widget = ClockSyncWarning(reader=lambda: tuple(reading))
    widget.set_environment('実機')
    assert not widget.isHidden() and '未成立' in widget.text()
    for phrase in ('同期成立まで', '再起動してください', '停止状態を確認'):
        assert phrase not in widget.text()
    assert '起動待ち・減速・停止は行いません' in widget.toolTip()
    reading[0] = True
    widget.refresh()
    assert widget.isHidden()
    reading[0] = False
    widget.refresh()
    assert not widget.isHidden() and '失われました' in widget.text()
    assert '起動待ち・減速・停止は行いません' in widget.toolTip()
    reading[0] = True
    widget.refresh()
    assert widget.isHidden()
    widget.set_environment('デジタルツイン')
    reading[0] = False
    widget.refresh()
    assert widget.isHidden()
    widget.close()
