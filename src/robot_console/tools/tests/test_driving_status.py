"""走行操作と同じ場所に、現在の判断を大きな文字・色で表示する。"""

from datetime import datetime, timezone
from pathlib import Path
import shutil
import subprocess
from types import SimpleNamespace as NS

import pytest
from PyQt5 import QtCore, QtWidgets

from robot_console.core.driving_status import driving_status
from robot_console.core.freshness import FreshnessLevel
from robot_console.core.snapshot_model import ConsoleSnapshot, FollowerView, OperationStateView
from robot_console.core.route_adapter import follower_view_from_msg
from robot_console.ui_qt.dashboard_tab import DashboardTab
from robot_console.web.json_codec import build_snapshot_payload


def sample(phase='none', kind='', **fields):
    snapshot = ConsoleSnapshot(operation_state=OperationStateView(phase='走行中'))
    snapshot.follower_state = FollowerView(
        state='RUNNING' if phase == 'none' else 'WAITING_OBSTACLE',
        route_version=3, obstacle_phase=phase, obstacle_class=kind,
        updated_at=datetime.now(timezone.utc), freshness=FreshnessLevel.OK, **fields)
    return snapshot


@pytest.mark.parametrize('phase,kind,tone,text', [
    ('none', '', 'good', '順調に走行中'),
    ('queue_rechecking', 'robot', 'warning', '再確認中'),
    ('recovery_planning', 'unknown', 'warning', 'GPTが検討中'),
    ('recovery_plan_ready', 'unknown', 'warning', '実行時刻を待機中'),
    ('recovery_wait', 'unknown', 'warning', '再試行を待機中'),
    ('recovery_returning', 'unknown', 'active', '同じ進行区間'),
    ('recovery_executing', 'fixed', 'active', '経路で回復中'),
    ('recovery_local_wait', 'fixed', 'warning', '通常回避を待機中'),
    ('recovery_local_avoiding', 'fixed', 'active', '通常回避中'),
    ('classifying', '', 'warning', '判定中'),
    ('waiting', 'person', 'warning', '人と判定'),
    ('waiting', 'robot', 'warning', 'ロボットと判定'),
    ('avoiding', 'fixed', 'active', '固定障害物を回避中'),
    ('retry_wait', 'unknown', 'warning', '再試行'),
    ('no_space', 'fixed', 'warning', '空間を確認中'),
    ('sensor_wait', 'unknown', 'warning', 'LiDAR情報'),
])
def test_action_and_classification_have_consistent_text_and_color(phase, kind, tone, text):
    status = driving_status(sample(phase, kind))
    assert text in status.headline and status.tone == tone


def test_wait_countdown_uses_controller_value_and_does_not_derive_local_policy():
    snapshot = sample('waiting', 'person', obstacle_confidence=.86,
                      obstacle_wait_remaining_sec=14.3, avoidance_attempt_count=4)
    status = driving_status(snapshot)
    assert '15 秒' in status.timing and '4 回' in status.timing
    assert '86%' in status.recognition
    payload = build_snapshot_payload(snapshot)
    assert payload['driving_status']['headline'] == status.headline
    assert payload['follower']['obstacle_wait_remaining_sec'] == 14.3


def test_prefetched_route_shows_execution_deadline_without_claiming_motion():
    status=driving_status(sample('recovery_plan_ready','unknown',obstacle_wait_remaining_sec=8.1))
    assert status.tone=='warning'
    assert '経路を保持' in status.headline
    assert '実行可能時刻まで 9 秒' in status.timing


@pytest.mark.parametrize('freshness', [FreshnessLevel.STALE, FreshnessLevel.LOST])
def test_stale_recognition_is_not_shown_as_current(freshness):
    snapshot = sample('waiting', 'person')
    snapshot.follower_state.freshness = freshness
    status = driving_status(snapshot)
    assert '途絶' in status.headline and '人と判定' not in status.recognition
    assert '未確認' in status.recognition
    assert status.tone != 'good'


def test_new_route_does_not_display_old_recognition():
    snapshot = sample('waiting', 'person')
    snapshot.route_state.route_version = 4
    assert driving_status(snapshot).headline == '経路更新を確認中'
    assert '人' not in driving_status(snapshot).recognition


def test_queue_actor_hold_has_no_countdown_to_overtaking():
    status = driving_status(sample('queue_hold', 'robot', obstacle_signal_queue=True))
    assert '信号待機列' in status.timing
    assert '追い越しません' in status.timing and '次の判断まで' not in status.timing


def test_network_failure_and_elapsed_deadline_remain_visible():
    status = driving_status(sample('waiting', 'unknown', obstacle_rationale='cli_failed',
                                   obstacle_wait_remaining_sec=0.))
    assert '通信できない' in status.detail and '不明' in status.recognition
    assert '経過済み' in status.timing


def test_front_blockage_is_not_reported_as_smooth_driving_before_classification():
    snapshot = sample()
    snapshot.follower_state.front_blocked = True
    status = driving_status(snapshot)
    assert '減速・停止' in status.headline and status.tone == 'warning'


def test_manual_resume_and_error_take_priority_over_avoidance():
    snapshot = sample('avoiding', 'fixed')
    snapshot.drive_mode_state.auto_resume_pending = True
    assert '操作待ち' in driving_status(snapshot).headline
    snapshot.operation_state.phase = '異常'
    assert driving_status(snapshot).tone == 'danger'


def test_follower_message_fields_reach_the_start_button_page_without_markup():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    from robot_console.core.console_core import ConsoleCore
    core = ConsoleCore()
    core.update_follower_state(NS(state='WAITING_OBSTACLE', route_version=3,
        active_waypoint_index=2, active_waypoint_label='E06', last_stagnation_reason='waiting_obstacle',
        avoidance_attempt_count=2, front_blocked=True, front_clearance_m=.6,
        left_offset_m=.7, right_offset_m=.8, obstacle_class='person', obstacle_confidence=.9,
        obstacle_phase='waiting', obstacle_rationale='<b>歩行者を確認</b>',
        obstacle_wait_remaining_sec=12., obstacle_signal_queue=False))
    tab = DashboardTab()
    tab.resize(1280, 900)
    tab.update_snapshot(core.build_snapshot())
    tab.show()
    app.processEvents()
    card = tab.driving_status_card
    assert '人と判定' in card.headline.text()
    assert '12 秒' in card.timing.text()
    assert card.property('tone') == 'warning'
    assert card.headline.font().pointSize() >= 24
    assert card.recognition.font().pointSize() >= 18
    assert card.detail.textFormat() == QtCore.Qt.PlainText
    assert '<b>' in card.detail.text()
    start = tab.manual_ops_card._start_button
    assert tab.isAncestorOf(card) and tab.isAncestorOf(start)
    assert card.isVisible() and start.isVisible()
    tab.close()
    core.shutdown()


def test_remote_card_hides_old_recognition_even_when_snapshot_fetch_hangs():
    node = shutil.which('node')
    if node is None:
        pytest.skip('JavaScript実行環境がないため遠隔カードの期限検査を省略')
    script = Path(__file__).parents[2] / 'robot_console/web/static/app.js'
    check = r'''
const fs = require('fs'), vm = require('vm'), assert = require('assert');
const nodes = {};
for (const id of ['driving-status', 'driving-headline', 'driving-recognition',
                  'driving-timing', 'driving-detail', 'freshness-indicator']) {
  nodes[id] = {dataset: {}, textContent: '', hidden: false};
}
const context = vm.createContext({Date, document: {getElementById: id => nodes[id] || null},
                                 window: {matchMedia: () => ({matches: false})}});
const source = fs.readFileSync(process.argv[1], 'utf8').split('\ninitMap();')[0];
vm.runInContext(source, context);
vm.runInContext("renderDrivingStatus({headline:'順調に走行中', recognition:'<img src=x>', timing:'', detail:'', tone:'good'})", context);
assert.equal(nodes['driving-status'].dataset.tone, 'good');
assert.equal(nodes['driving-recognition'].textContent, '<img src=x>');
vm.runInContext('lastSnapshotSuccessAt = Date.now() - 4000; renderFreshnessIndicator()', context);
assert.equal(nodes['driving-status'].dataset.tone, 'danger');
assert(nodes['driving-recognition'].textContent.includes('未確認'));
assert(!nodes['driving-headline'].textContent.includes('順調'));
'''
    result = subprocess.run([node, '-e', check, str(script)], capture_output=True, text=True, timeout=10.)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('size', [(1280, 720), (1024, 768)])
@pytest.mark.parametrize('phase,kind', [('waiting', 'person'), ('queue_hold', 'robot'), ('avoiding', 'cone'),
                                      ('recovery_planning', 'unknown'), ('recovery_plan_ready', 'unknown')])
def test_large_live_status_and_start_controls_fit_compact_window(size, phase, kind):
    from robot_console.ui_qt.main_window import MainWindow
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    snapshot = sample(phase, kind, obstacle_confidence=.91, obstacle_wait_remaining_sec=13.,
                      obstacle_signal_queue=phase == 'queue_hold')
    snapshot.task_a_recovery = dict(enabled=True)
    window = MainWindow()
    window.clock_sync_warning._timer.stop()
    window.clock_sync_warning._reader = lambda: (False, 'PC時刻の監視情報が届いていません')
    window.clock_sync_warning.refresh()
    window.update_snapshot(snapshot)
    window.resize(*size)
    window.show()
    app.processEvents()
    assert (window.width(), window.height()) == size
    for widget in (window.dashboard_tab.driving_status_card,
                   window.dashboard_tab.manual_ops_card._start_button,
                   window.dashboard_tab.manual_ops_card._nearby_button,
                   window.dashboard_tab.manual_ops_card._clear_button,
                   window.dashboard_tab.manual_ops_card._task_a_exit_button):
        assert widget.isVisible()
        assert window.rect().contains(QtCore.QRect(widget.mapTo(window, QtCore.QPoint()), widget.size()))
    window.close()
