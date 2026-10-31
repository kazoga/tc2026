"""PyQt5ローカルUIのメインウィンドウ。"""

from __future__ import annotations

from typing import List, Optional

from PyQt5 import QtWidgets

from ..core.console_core import ConsoleCore
from ..core.snapshot_model import ConsoleSnapshot
from ..utils import NodeLaunchStatus
from .console_log_tab import ConsoleLogTab
from .dashboard_tab import DashboardTab
from .gnss_tab import GnssTab
from .launch_settings_tab import LaunchSettingsTab
from .map_creation_tab import MapCreationTab
from .localization_sensor_tab import LocalizationSensorTab
from .widgets.layout import make_scrollable, CONSOLE_STYLE
from .widgets.clock_sync_warning import ClockSyncWarning
from .widgets.voice_card import VoiceCard
from .widgets.typography import BASE_FONT_POINT_SIZE

WINDOW_TITLE = 'Robot Console'
DEFAULT_WINDOW_WIDTH = 1280
DEFAULT_WINDOW_HEIGHT = 720

TAB_TITLE_DASHBOARD = '運行'
TAB_TITLE_LOCALIZATION_SENSOR = '地図・センサ'
TAB_TITLE_LAUNCH_SETTINGS = '起動・設定'
TAB_TITLE_CONSOLE_LOG = 'コンソールログ'


class MainWindow(QtWidgets.QMainWindow):
    """運行・設定・記録を扱うPyQt5メインウィンドウ。

    文字と操作部品は実寸で表示し、詳細の多いページだけをスクロールする。
    時刻同期警告は異常時のみ全タブ上部に表示する。
    """

    def __init__(
        self,
        parent: Optional[QtWidgets.QWidget] = None,
        *,
        core: Optional[ConsoleCore] = None,
    ) -> None:
        super().__init__(parent)
        self._core = core
        self._analysis_dialogs = []
        self._bag_context_error = ""
        self._apply_base_font()
        self.setStyleSheet(CONSOLE_STYLE)
        self.setWindowTitle(WINDOW_TITLE)
        self.resize(DEFAULT_WINDOW_WIDTH, DEFAULT_WINDOW_HEIGHT)

        self.dashboard_tab = DashboardTab()
        # 画像パネルはメタ情報を `ConsoleSnapshot` から、画像本体を `ImageStore` から
        # 取得する2系統構成のため、`ConsoleCore` が保持する `ImageStore` をそのまま
        # 渡す。渡さない場合はタブ側が空の `ImageStore` を生成し、画像を受信しても
        # 全パネルが `No Image` のままになる。
        self.localization_sensor_tab = LocalizationSensorTab(
            image_store=core.image_store if core is not None else None
        )
        self.launch_settings_tab = LaunchSettingsTab()
        self.console_log_tab = ConsoleLogTab()
        self.gnss_tab = GnssTab()

        self.tab_widget = QtWidgets.QTabWidget()
        self.tab_widget.setObjectName("mainTabs")
        self.tab_widget.setUsesScrollButtons(True)
        self.recording_tab = QtWidgets.QWidget()
        recording_layout = QtWidgets.QVBoxLayout(self.recording_tab)
        recording_layout.setContentsMargins(20, 20, 20, 20)
        guide = QtWidgets.QLabel('センサログを記録する\n起動・設定で場所と構成を選択 → 運行でノード起動 → 記録開始 → 停車後に停止・保存')
        guide.setWordWrap(True)
        recording_layout.addWidget(guide)
        recording_layout.addWidget(self.dashboard_tab.bag_card)
        self.rtk_analysis_button = QtWidgets.QPushButton('保存ログのRTK評価…')
        self.rtk_analysis_button.clicked.connect(self._show_rtk_analysis)
        recording_layout.addWidget(self.rtk_analysis_button)
        recording_layout.addWidget(self.dashboard_tab.survey_card)
        recording_layout.addStretch(1)

        self.voice_tab = QtWidgets.QWidget()
        voice_layout = QtWidgets.QVBoxLayout(self.voice_tab)
        voice_layout.setContentsMargins(36, 36, 36, 36)
        self.voice_card = VoiceCard()
        voice_layout.addWidget(self.voice_card)
        voice_layout.addStretch(1)

        self.map_creation_tab = MapCreationTab()
        self.map_creation_tab.map_selected.connect(self._select_created_map)
        self.map_creation_tab.route_generation_requested.connect(self._show_route_generation)
        for page, title in (
            (self.dashboard_tab, TAB_TITLE_DASHBOARD),
            (self.launch_settings_tab, TAB_TITLE_LAUNCH_SETTINGS),
            (self.recording_tab, 'ログ記録'),
            (self.map_creation_tab, '地図作成'),
            (self.localization_sensor_tab, TAB_TITLE_LOCALIZATION_SENSOR),
            (self.gnss_tab, 'GNSS・基地局'),
            (self.voice_tab, '音声案内'),
            (self.console_log_tab, TAB_TITLE_CONSOLE_LOG),
        ):
            if page is not self.dashboard_tab:
                make_scrollable(page)
            self.tab_widget.addTab(page, title)
        self.tab_widget.setCurrentWidget(self.dashboard_tab)

        self.clock_sync_warning = ClockSyncWarning()
        self.clock_sync_warning.set_environment(self.launch_settings_tab.environment)
        content = QtWidgets.QWidget()
        content_layout = QtWidgets.QVBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(0)
        content_layout.addWidget(self.clock_sync_warning)
        content_layout.addWidget(self.tab_widget, 1)
        self.setCentralWidget(content)

        self.dashboard_tab.node_health_card.profile_selected.connect(
            self._on_node_health_profile_selected
        )
        self.launch_settings_tab.plan_changed.connect(self._on_launch_plan_changed)
        self.launch_settings_tab.business_mode_changed.connect(self._on_business_mode_changed)
        self._on_launch_plan_changed()
        self._resume_dialog = None
        self._latest_snapshot = ConsoleSnapshot()
        self._update_bag_destination()
        self.dashboard_tab.manual_ops_card.nearby_resume_requested.connect(self._show_nearby_resume)
        self.localization_sensor_tab.nearby_resume_requested.connect(self._show_nearby_resume)

        if self._core is not None:
            self.voice_card.start_requested.connect(lambda: self._core.request_launch('robot_voice'))
            self.voice_card.stop_requested.connect(lambda: self._core.request_stop('robot_voice'))
            self.voice_card.command_requested.connect(self._core.send_voice_command)
            self.dashboard_tab.survey_card.command_requested.connect(self._core.send_survey_command)
            self.dashboard_tab.bag_card.start_requested.connect(self._start_bag)
            self.dashboard_tab.bag_card.stop_requested.connect(self._stop_bag)
            self.dashboard_tab.launch_control_card.launch_requested.connect(
                self._core.request_launch
            )
            self.dashboard_tab.launch_control_card.stop_requested.connect(
                self._core.request_stop
            )
            self.dashboard_tab.launch_control_card.launch_all_requested.connect(
                self._on_launch_all_requested
            )
            self.dashboard_tab.launch_control_card.stop_all_requested.connect(
                self._on_stop_all_requested
            )
            self.dashboard_tab.manual_ops_card.manual_start_requested.connect(
                self._core.send_manual_start
            )
            self.dashboard_tab.manual_ops_card.sig_recog_requested.connect(
                self._core.send_sig_recog
            )
            self.dashboard_tab.manual_ops_card.road_blocked_requested.connect(
                self._core.send_road_blocked
            )
            self.dashboard_tab.manual_ops_card.obstacle_hint_override_requested.connect(
                self._core.send_obstacle_hint_override
            )
            self.dashboard_tab.manual_ops_card.obstacle_hint_stop_requested.connect(
                self._core.send_obstacle_hint_stop
            )
            self.dashboard_tab.manual_ops_card.frame_image_requested.connect(
                self._core.send_frame_image_request
            )
            self.launch_settings_tab.param_changed.connect(
                lambda profile_id, text: self._core.update_selected_param(
                    profile_id, text or None
                )
            )
            self.launch_settings_tab.alternate_toggled.connect(
                self._core.update_use_alternate_launch
            )
            self.launch_settings_tab.simulator_toggled.connect(
                self._core.update_simulator_enabled
            )
            self.launch_settings_tab.argument_changed.connect(
                self._core.update_launch_override
            )
            # 起動時点のコンボ選択値（既定値）もConsoleCoreへ反映しておく。
            # 以降の変更は business_mode_changed シグナル経由で伝わる。
            self._core.update_business_mode(
                self.launch_settings_tab.environment, self.launch_settings_tab.drive_mode
            )

    def _open_analysis(self, operation, source):
        from .widgets.offline_analysis_dialog import OfflineAnalysisDialog
        dialog = OfflineAnalysisDialog(operation, source, self)
        dialog.route_selected.connect(self._prepare_generated_route)
        self._analysis_dialogs.append(dialog)
        dialog.show()
        return dialog

    def _show_rtk_analysis(self):
        bag = self._latest_snapshot.bag_state
        self._open_analysis('rtk', bag.output if bag.state == 'SAVED' else '')

    def _show_route_generation(self, manifest):
        self._open_analysis('route', manifest)

    def _prepare_generated_route(self, directory, manifest):
        import json
        from pathlib import Path
        active = any(self._latest_snapshot.launch_profiles.get(pid)
                     and self._latest_snapshot.launch_profiles[pid].status in
                     (NodeLaunchStatus.RUNNING, NodeLaunchStatus.STARTING, NodeLaunchStatus.STOPPING)
                     for pid in ('icart_real_survey', 'icart_icp_route', 'icart_recorded_route'))
        if active or self._latest_snapshot.bag_state.state in ('STARTING', 'RECORDING', 'STOPPING'):
            QtWidgets.QMessageBox.warning(self, '構成を停止してください', 'ログを保存し、運行画面で走行構成を停止してから設定を渡してください。')
            return
        try:
            from icart_mapping.park_workflow import validate_route_result
            route, data = validate_route_result(Path(directory).parent)
            if route['directory'] != directory or data['map_manifest'] != manifest:
                raise ValueError('地図とルートの組合せが一致しません')
            config = json.loads((Path(manifest).parent/'job.json').read_text())
            self.launch_settings_tab.configure_recorded_workflow('icart_icp_route', dict(
                route_directory=directory, icp_map_manifest=manifest,
                icp_backend_python_path=config['backend'], antenna_baseline_m='0',
                master_forward_m='', output_root='auto'))
            self.tab_widget.setCurrentWidget(self.launch_settings_tab)
        except (ValueError, KeyError, OSError) as error:
            QtWidgets.QMessageBox.warning(self, '結果を確認してください', str(error))

    def _show_nearby_resume(self):
        from .widgets.route_resume_dialog import RouteResumeDialog
        if self._resume_dialog is None:
            self._resume_dialog = RouteResumeDialog(self)
            if self._core is not None:
                self._resume_dialog.select_start_requested.connect(self._core.select_route_start)
                self._resume_dialog.start_requested.connect(self._core.send_manual_start)
        self._resume_dialog.update_snapshot(self._latest_snapshot)
        self._resume_dialog.show()
        self._resume_dialog.raise_()

    def _select_created_map(self, manifest: str, backend: str) -> None:
        try:
            self.launch_settings_tab.configure_icp_map(manifest, backend)
        except (ValueError, OSError, KeyError) as error:
            QtWidgets.QMessageBox.warning(self, '地図と経路を確認してください', str(error))
            return
        self.tab_widget.setCurrentWidget(self.launch_settings_tab)

    def closeEvent(self, event) -> None:
        self.map_creation_tab.shutdown()
        for dialog in self._analysis_dialogs:
            dialog.close()
        super().closeEvent(event)

    def _update_bag_destination(self):
        card = self.dashboard_tab.bag_card
        if self.launch_settings_tab.environment != '実機' or self.launch_settings_tab.drive_mode != 'ログ記録':
            card.set_automatic_directory(None)
            return
        from pathlib import Path
        from icart_bringup.record_paths import site_record_root
        snapshot = getattr(self, '_latest_snapshot', None)
        survey = snapshot.survey_state if snapshot else {}
        if survey.get('connected') and survey.get('directory'):
            directory = str(Path(survey['directory']).parent/'bags')
        else:
            state = self.launch_settings_tab.state_for('icart_real_survey')
            try:
                directory = str(site_record_root(state.override_inputs.get('site', ''))/'日時（起動時に作成）'/'bags')
            except ValueError:
                directory = '場所を選択し、ログ記録用ノードを起動すると自動設定されます'
        card.set_automatic_directory(directory)

    def _start_bag(self, directory: str) -> None:
        self._bag_context_error = ""
        if self.launch_settings_tab.environment == '実機' and self.launch_settings_tab.drive_mode == 'ログ記録':
            from pathlib import Path
            survey = self._core.build_snapshot().survey_state
            session = Path(survey.get('directory', '')).parent/'session'
            if not survey.get('connected') or not (session/'session.yaml').is_file():
                self.dashboard_tab.bag_card.status.setText('ログ記録用ノードの起動と接続を待ってください')
                return
            # 記録と地図作成が同じセッション設定を参照する。
            import json
            try:
                if self._core.bag_recorder.start(str(session.parent/'bags')):
                    state = self._core.bag_recorder.snapshot()
                    Path(state.output + '.context.json').write_text(json.dumps(
                        dict(session=str(session), bag=state.output), ensure_ascii=False, indent=2))
            except OSError as error:
                # 記録が始まった場合は停止・保存操作を維持する。
                self.dashboard_tab.bag_card.update_state(self._core.bag_recorder.snapshot())
                self._bag_context_error = '記録設定の関連付けを保存できません：' + str(error)
                self.dashboard_tab.bag_card.output.setText(self._bag_context_error)
                return
        else:
            self._core.bag_recorder.start(directory)
        self.dashboard_tab.bag_card.update_state(self._core.bag_recorder.snapshot())

    def _stop_bag(self) -> None:
        self._core.bag_recorder.stop()
        self.dashboard_tab.bag_card.update_state(self._core.bag_recorder.snapshot())

    def update_snapshot(self, snapshot: ConsoleSnapshot) -> None:
        """`ConsoleSnapshot` を各タブへ配布する（QTimer駆動でConsoleCoreから呼ばれる）。"""

        self._latest_snapshot = snapshot
        bag = snapshot.bag_state
        if bag.state == 'SAVED' and bag.output and bag.output != getattr(self, '_last_catalogued_bag', None):
            if self.map_creation_tab.notify_saved_bag(bag.output):
                self._last_catalogued_bag = bag.output
        if self._resume_dialog is not None and self._resume_dialog.isVisible():
            self._resume_dialog.update_snapshot(snapshot)
        self.dashboard_tab.update_snapshot(snapshot)
        if self._bag_context_error:
            self.dashboard_tab.bag_card.output.setText(self._bag_context_error)
        self.rtk_analysis_button.setEnabled(snapshot.bag_state.state not in ('STARTING', 'RECORDING', 'STOPPING'))
        self._update_bag_destination()
        self.gnss_tab.update_snapshot(snapshot)
        self.localization_sensor_tab.update_snapshot(snapshot)
        self.console_log_tab.update_snapshot(snapshot)
        self.launch_settings_tab.update_launch_states(snapshot.launch_profiles)
        self.voice_card.update_state(snapshot.voice_state, snapshot.launch_profiles.get('robot_voice'))
        active = [pid for pid, state in snapshot.launch_profiles.items()
                  if state.status in (NodeLaunchStatus.RUNNING, NodeLaunchStatus.STARTING,
                                      NodeLaunchStatus.STOPPING)]
        if active != getattr(self, '_active_profile_ids', []):
            self._active_profile_ids = active
            self._on_launch_plan_changed()

    def _on_launch_all_requested(self, profile_ids: List[str]) -> None:
        """起動予定ノード一覧（プラン）の一括起動要求を反映する。"""

        if self._core is None:
            return
        for profile_id in profile_ids:
            self._core.request_launch(profile_id)

    def _on_stop_all_requested(self, profile_ids: List[str]) -> None:
        """起動予定ノード一覧（プラン）の一括停止要求を反映する。"""

        if self._core is None:
            return
        for profile_id in profile_ids:
            self._core.request_stop(profile_id)

    def _on_business_mode_changed(self, environment: str, drive_mode: str) -> None:
        """起動・設定タブの業務モード選択を、ConsoleCoreと起動操作カードへ反映する。"""

        self.clock_sync_warning.set_environment(environment)
        self._update_bag_destination()
        if self._core is not None:
            self._core.update_business_mode(environment, drive_mode)
        self._on_launch_plan_changed()

    def _on_node_health_profile_selected(self, profile_id: str) -> None:
        """Node Healthカードのチップ選択を受け、コンソールログタブへ遷移する（9章 画面間導線）。"""

        self.console_log_tab.select_profile(profile_id)
        self.tab_widget.setCurrentWidget(self.console_log_tab)

    def _on_launch_plan_changed(self) -> None:
        """起動・設定タブの起動予定ノード一覧を、ダッシュボードの起動操作カードへ反映する。"""

        self.dashboard_tab.launch_control_card.update_plan(
            environment=self.launch_settings_tab.environment,
            drive_mode=self.launch_settings_tab.drive_mode,
            ordered_profile_ids=list(self.launch_settings_tab.plan.ordered_profile_ids),
            profiles_by_id=self.launch_settings_tab.profiles_by_id,
            active_profile_ids=getattr(self, '_active_profile_ids', []),
        )

    @staticmethod
    def _apply_base_font() -> None:
        """走行中に数m離れた位置からでも判読しやすいよう、既定フォントを拡大する。"""

        app = QtWidgets.QApplication.instance()
        if app is None:
            return
        font = app.font()
        font.setPointSize(BASE_FONT_POINT_SIZE)
        app.setFont(font)
