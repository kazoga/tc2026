"""MainWindow骨格の自動テスト（`QT_QPA_PLATFORM=offscreen` 前提）。"""

import os
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import pytest
from PIL import Image
from PyQt5 import QtWidgets

from robot_console.core.freshness import FreshnessLevel
from robot_console.core.image_store import ImageStore
from robot_console.core.launch_profile import LaunchProfileState
from robot_console.core.snapshot_model import ConsoleSnapshot, HealthSummaryView, ImageReference
from robot_console.utils import NodeLaunchStatus
from robot_console.ui_qt.main_window import (
    TAB_TITLE_CONSOLE_LOG,
    TAB_TITLE_DASHBOARD,
    TAB_TITLE_LAUNCH_SETTINGS,
    TAB_TITLE_LOCALIZATION_SENSOR,
    MainWindow,
)


@pytest.fixture(scope='module')
def qt_app():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    yield app


def test_main_window_has_task_tabs_without_park_page(qt_app):
    window = MainWindow()
    tab_widget = window.tab_widget

    assert [tab_widget.tabText(i) for i in range(tab_widget.count())] == [
        TAB_TITLE_DASHBOARD, TAB_TITLE_LAUNCH_SETTINGS, 'ログ記録', '地図作成',
        TAB_TITLE_LOCALIZATION_SENSOR, 'GNSS・基地局', '音声案内', TAB_TITLE_CONSOLE_LOG]
    assert tab_widget.currentWidget() is window.dashboard_tab


def test_main_window_has_no_status_bar(qt_app):
    window = MainWindow()
    # QMainWindow は statusBar() を一度も呼ばない限りステータスバーを生成しない。
    assert window.findChild(QtWidgets.QStatusBar) is None


def test_numbered_start_entry_opens_shared_selection_dialog(qt_app):
    window = MainWindow()
    window.dashboard_tab.manual_ops_card._numbered_button.click()
    dialog = window._resume_dialog
    assert dialog is not None and dialog.isVisible()
    assert dialog.number_input.isEnabled()
    assert not dialog.apply_button.isEnabled() and not dialog.start_button.isEnabled()
    window.localization_sensor_tab.numbered_start_requested.emit()
    assert window._resume_dialog is dialog
    dialog.close()
    window.close()


def test_central_widget_uses_native_layout(qt_app):
    window = MainWindow()
    content = window.centralWidget()
    assert isinstance(content.layout(), QtWidgets.QVBoxLayout)
    assert not content.findChildren(QtWidgets.QGraphicsView)
    assert window.tab_widget.parent() is content
    assert window.clock_sync_warning.parent() is content
    assert not hasattr(window, 'park_tab')


def test_node_health_chip_click_navigates_to_console_log_tab(qt_app):
    window = MainWindow()
    window.dashboard_tab.update_snapshot(
        ConsoleSnapshot(
            health=[
                HealthSummaryView(
                    profile_id='obstacle_monitor', status='ERROR', health=FreshnessLevel.LOST
                )
            ]
        )
    )
    window.console_log_tab.update_snapshot(ConsoleSnapshot())

    chip = window.dashboard_tab.node_health_card._chip_layout.itemAt(0).widget()
    chip.click()

    assert window.tab_widget.currentWidget() is window.console_log_tab
    assert window.console_log_tab._selected_profile_id == 'obstacle_monitor'


def test_all_tabs_are_reachable_by_tab_selection(qt_app):
    """画面切り替えはタブ操作で行う（9章 画面間導線）。

    行き先を指定するだけの遷移ボタンは置かない方針のため、全タブがタブ選択で
    到達できることを保証する。
    """

    window = MainWindow()

    for tab in (
        window.localization_sensor_tab,
        window.launch_settings_tab,
        window.console_log_tab,
        window.dashboard_tab,
    ):
        window.tab_widget.setCurrentWidget(tab)
        assert window.tab_widget.currentWidget() is tab


def test_navigation_only_buttons_are_not_placed_on_screens(qt_app):
    """タブと重複する遷移ボタンを持たないことを確認する（9章）。

    ダッシュボードは走行中に常時見る画面であり、タブで代替できるボタンで
    表示面積を消費しない。
    """

    window = MainWindow()

    for tab in (
        window.dashboard_tab,
        window.localization_sensor_tab,
        window.console_log_tab,
    ):
        labels = [button.text() for button in tab.findChildren(QtWidgets.QPushButton)]
        assert 'ダッシュボードへ戻る' not in labels
        assert '自己位置・センサ情報を見る' not in labels


def test_launch_settings_plan_changes_propagate_to_dashboard_launch_control_card(qt_app):
    window = MainWindow()

    window.launch_settings_tab._environment_combo.setCurrentText('実機')
    window.launch_settings_tab._drive_mode_combo.setCurrentText('自律走行')
    window.launch_settings_tab._on_apply_preset_clicked()

    card = window.dashboard_tab.launch_control_card
    assert '実機 / 自律走行' in card._plan_summary.text()
    assert card._ordered_profile_ids == window.launch_settings_tab.plan.ordered_profile_ids
    assert card._node_combo.count() == len(window.launch_settings_tab.plan.ordered_profile_ids)


@pytest.mark.parametrize('simulator', [False, True])
def test_failed_stop_with_remaining_pid_stays_in_stop_all(qt_app, simulator):
    window = MainWindow()
    state = LaunchProfileState('icart_icp_route', status=NodeLaunchStatus.ERROR)
    if simulator:
        state.simulator_process_id = 123
    else:
        state.process_id = 123
    window.update_snapshot(ConsoleSnapshot(launch_profiles={'icart_icp_route': state}))
    card = window.dashboard_tab.launch_control_card
    received = []
    card.stop_all_requested.connect(received.append)
    card.stop_all_button.click()
    assert 'icart_icp_route' in received[0]
    window.close()


def test_update_snapshot_fans_out_to_dashboard_and_localization_and_log_tabs(qt_app):
    window = MainWindow()
    snapshot = ConsoleSnapshot(
        health=[HealthSummaryView(profile_id='route_manager', status='RUNNING')]
    )

    window.update_snapshot(snapshot)

    assert window.dashboard_tab.node_health_card._chip_layout.count() == 1
    assert window.localization_sensor_tab._phase_label.text() == snapshot.operation_state.phase


def test_update_snapshot_reflects_launch_states_into_launch_settings_tab(qt_app):
    window = MainWindow()
    snapshot = ConsoleSnapshot(
        launch_profiles={
            'route_manager': LaunchProfileState(
                profile_id='route_manager',
                status=NodeLaunchStatus.RUNNING,
                process_id=4242,
            )
        }
    )

    window.update_snapshot(snapshot)

    state = window.launch_settings_tab.state_for('route_manager')
    assert state.status == NodeLaunchStatus.RUNNING
    assert state.process_id == 4242


class _FakeConsoleCore:
    """LaunchControlCard/ManualOpsCardのシグナル配線確認用の簡易ダブル。"""

    def __init__(self) -> None:
        self.image_store = ImageStore()
        self.launched: list = []
        self.stopped: list = []
        self.manual_start_calls: list = []
        self.task_a_exit_calls = 0
        self.sig_recog_calls: list = []
        self.road_blocked_calls: list = []
        self.obstacle_hint_override_calls: list = []
        self.obstacle_hint_stop_calls = 0
        self.frame_image_calls: list = []
        self.selected_param_calls: list = []
        self.use_alternate_launch_calls: list = []
        self.simulator_enabled_calls: list = []
        self.launch_override_calls: list = []
        self.business_mode_calls: list = []
        self.voice_commands: list = []
        self.gpt_test_mode_calls: list = []

    def request_gpt_test_mode(self, enabled):
        self.gpt_test_mode_calls.append(enabled)

    def request_launch(self, profile_id: str) -> None:
        self.launched.append(profile_id)

    def request_stop(self, profile_id: str) -> None:
        self.stopped.append(profile_id)

    def send_survey_command(self, value: str) -> None:
        pass

    def send_voice_command(self, value: str) -> None:
        self.voice_commands.append(value)

    def send_manual_start(self, value: bool) -> None:
        self.manual_start_calls.append(value)

    def resume_task_a_exit(self) -> None:
        self.task_a_exit_calls += 1

    def send_sig_recog(self, value: int) -> None:
        self.sig_recog_calls.append(value)

    def send_road_blocked(self, value: bool) -> None:
        self.road_blocked_calls.append(value)

    def send_obstacle_hint_override(self, active, front_clearance_m, left_offset_m, right_offset_m) -> None:
        self.obstacle_hint_override_calls.append(
            (active, front_clearance_m, left_offset_m, right_offset_m)
        )

    def send_obstacle_hint_stop(self) -> None:
        self.obstacle_hint_stop_calls += 1

    def send_frame_image_request(self, path: str) -> None:
        self.frame_image_calls.append(path)

    def update_selected_param(self, profile_id: str, param_path) -> None:
        self.selected_param_calls.append((profile_id, param_path))

    def update_use_alternate_launch(self, profile_id: str, enabled: bool) -> None:
        self.use_alternate_launch_calls.append((profile_id, enabled))

    def update_simulator_enabled(self, profile_id: str, enabled: bool) -> None:
        self.simulator_enabled_calls.append((profile_id, enabled))

    def update_launch_override(self, profile_id: str, key: str, value: str) -> None:
        self.launch_override_calls.append((profile_id, key, value))

    def update_business_mode(self, environment: str, drive_mode: str) -> None:
        self.business_mode_calls.append((environment, drive_mode))


def test_launch_requested_signal_calls_core_request_launch(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.dashboard_tab.launch_control_card.launch_requested.emit('rtk_gps_um982')

    assert core.launched == ['rtk_gps_um982']


def test_stop_requested_signal_calls_core_request_stop(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.dashboard_tab.launch_control_card.stop_requested.emit('rtk_gps_um982')

    assert core.stopped == ['rtk_gps_um982']


def test_launch_all_requested_signal_calls_core_request_launch_for_each_id(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.dashboard_tab.launch_control_card.launch_all_requested.emit(['a', 'b'])

    assert core.launched == ['a', 'b']


def test_stop_all_requested_signal_calls_core_request_stop_for_each_id(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.dashboard_tab.launch_control_card.stop_all_requested.emit(['a', 'b'])

    assert core.stopped == ['a', 'b']


def test_launch_signals_are_not_connected_when_core_is_none(qt_app):
    window = MainWindow()

    # coreが無い場合でも例外を送出しないことのみ確認する。
    window.dashboard_tab.launch_control_card.launch_requested.emit('rtk_gps_um982')


def test_launch_settings_tab_param_changed_signal_calls_core_update_selected_param(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.launch_settings_tab.param_changed.emit('route_planner', 'params/inagi.yaml')

    assert core.selected_param_calls == [('route_planner', 'params/inagi.yaml')]


def test_launch_settings_tab_param_changed_signal_converts_empty_text_to_none(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.launch_settings_tab.param_changed.emit('route_planner', '')

    assert core.selected_param_calls == [('route_planner', None)]


def test_launch_settings_tab_alternate_and_simulator_toggles_call_core(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.launch_settings_tab.alternate_toggled.emit('robot_navigator', True)
    window.launch_settings_tab.simulator_toggled.emit('robot_navigator', True)

    assert core.use_alternate_launch_calls == [('robot_navigator', True)]
    assert core.simulator_enabled_calls == [('robot_navigator', True)]


def test_launch_settings_tab_argument_changed_signal_calls_core_update_launch_override(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    window.launch_settings_tab.argument_changed.emit('drive_mode_manager', 'joy_input', 'ps3_joy_sim')

    assert core.launch_override_calls == [('drive_mode_manager', 'joy_input', 'ps3_joy_sim')]


def test_manual_ops_card_signals_are_connected_to_core(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)
    manual_ops_card = window.dashboard_tab.manual_ops_card
    manual_input_card = window.dashboard_tab.manual_input_card

    manual_ops_card.manual_start_requested.emit(True)
    manual_ops_card.task_a_exit_requested.emit()
    manual_input_card.sig_recog_requested.emit(2)
    manual_input_card.road_blocked_requested.emit(True)
    manual_input_card.obstacle_hint_override_requested.emit(True, 1.0, 0.1, 0.2)
    manual_input_card.obstacle_hint_stop_requested.emit()
    manual_input_card.frame_image_requested.emit('/tmp/frame.png')

    assert core.manual_start_calls == [True]
    assert core.task_a_exit_calls == 1
    assert core.sig_recog_calls == [2]
    assert core.road_blocked_calls == [True]
    assert core.obstacle_hint_override_calls == [(True, 1.0, 0.1, 0.2)]
    assert core.obstacle_hint_stop_calls == 1
    assert core.frame_image_calls == ['/tmp/frame.png']


def test_settings_preset_updates_dashboard_launch_plan(qt_app):
    window = MainWindow()
    window.launch_settings_tab.apply_preset('シミュレーション', 'ログ記録')
    assert window.launch_settings_tab.plan.ordered_profile_ids == [
        'obstacle_route_sim', 'drive_mode_manager']
    assert window.dashboard_tab.launch_control_card._ordered_profile_ids == [
        'obstacle_route_sim', 'drive_mode_manager']


def test_business_mode_selection_is_pushed_to_core(qt_app):
    """業務モードはROS topicから得られないため、選択値をConsoleCoreへ渡す必要がある。"""

    core = _FakeConsoleCore()
    window = MainWindow(core=core)

    assert core.business_mode_calls == [('実機', '自律走行')]

    window.launch_settings_tab._environment_combo.setCurrentText('シミュレーション')

    assert core.business_mode_calls[-1] == ('シミュレーション', '自律走行')


def test_entry_environment_updates_both_tabs_and_core(qt_app):
    core = _FakeConsoleCore()
    window = MainWindow(core=core)
    window.launch_settings_tab.set_business_mode('デジタルツイン', '自律走行')
    assert core.business_mode_calls[-1] == ('デジタルツイン', '自律走行')
    assert 'デジタルツイン' in window.dashboard_tab.launch_control_card._plan_summary.text()


def test_sensor_panel_renders_image_from_core_image_store(qt_app):
    """画像本体は `ConsoleCore.image_store` 経由で渡るため、共有されている必要がある。

    `MainWindow` がタブへ `image_store` を渡さないと、タブ側が空の `ImageStore` を
    生成し、画像を受信しても全パネルが `No Image` のままになる。
    """

    core = _FakeConsoleCore()
    core.image_store.set('sensor_viewer', Image.new('RGB', (8, 8), color='blue'))
    window = MainWindow(core=core)

    window.update_snapshot(
        ConsoleSnapshot(
            sensor_panels=[
                ImageReference(
                    panel_id='sensor_viewer',
                    title='Sensor Viewer',
                    topic='/sensor_viewer',
                    image_id='sensor_viewer',
                    freshness=FreshnessLevel.OK,
                )
            ]
        )
    )

    tab = window.localization_sensor_tab
    assert tab._image_store is core.image_store
    panel = next(
        panel for panel in tab._panels.values() if panel.title() == 'Sensor Viewer'
    )
    assert panel._image_label.pixmap() is not None
    assert not panel._image_label.pixmap().isNull()


@pytest.mark.parametrize('size', [(1280, 720), (1024, 768), (1440, 900)])
@pytest.mark.parametrize('task_a', [False, True])
def test_drive_controls_stay_visible_when_switching_diagnostics(qt_app, size, task_a):
    from PyQt5 import QtCore
    snapshot = ConsoleSnapshot()
    snapshot.task_a_recovery = dict(enabled=task_a)
    if task_a:
        snapshot.task_a_resume = dict(message='退出後の開始点は設定済みですが停止確認が完了していません。再開せず再確認してください: 車体速度が停止条件を満たしていません。')
    snapshot.icp_status = dict(connected=True, state='ICP_TRACKING', has_pose=True,
        map_correction_age_s=.1, metrics=dict(overlap=.98, median_m=.135))
    window = MainWindow()
    window.clock_sync_warning._timer.stop()
    window.clock_sync_warning._reader = lambda: (False, 'PC時刻の監視情報が届いていません')
    window.clock_sync_warning.refresh()
    window.update_snapshot(snapshot)
    window.resize(*size)
    window.show()
    qt_app.processEvents()
    assert window.width() == size[0]
    assert window.height() == size[1]
    card = window.dashboard_tab.manual_ops_card
    for index in range(window.dashboard_tab.detail_tabs.count()):
        window.dashboard_tab.detail_tabs.setCurrentIndex(index)
        qt_app.processEvents()
        buttons = (card._start_button, card._nearby_button, card._clear_button)
        if task_a:
            buttons += (card._task_a_exit_button,)
        for button in buttons:
            assert button.isVisible()
            rect = QtCore.QRect(button.mapTo(window, QtCore.QPoint()), button.size())
            assert window.rect().contains(rect)
        assert card._start_button.height() >= 52
    calls = []
    card.manual_start_requested.connect(calls.append)
    card._start_button.click()
    assert calls == [True]
    window.close()


def test_recording_keeps_session_context_without_park_page(qt_app, tmp_path):
    import json
    from robot_console.core.bag_recorder import BagState
    from types import SimpleNamespace
    session = tmp_path / 'session'
    session.mkdir()
    (session / 'session.yaml').write_text('site: inagi')
    output = tmp_path / 'bags' / 'capture'
    output.mkdir(parents=True)
    state = BagState(state='RECORDING', output=str(output))
    calls = []
    core = _FakeConsoleCore()
    core.build_snapshot = lambda: ConsoleSnapshot(survey_state=dict(
        connected=True, directory=str(tmp_path / 'survey')))
    core.bag_recorder = SimpleNamespace(
        start=lambda path: calls.append(path) or True, snapshot=lambda: state)
    window = MainWindow(core=core)
    window.launch_settings_tab.set_business_mode('実機', 'ログ記録')
    window.recording_tab.start_bag('ignored')
    assert calls == [str(tmp_path / 'bags')]
    assert json.loads(Path(str(output) + '.context.json').read_text())['session'] == str(session)
    assert window.recording_tab.bag_card.stop_button.isEnabled()
    window.close()
