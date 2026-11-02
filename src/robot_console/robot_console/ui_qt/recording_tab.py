"""ログ記録・ルート採取の操作と記録時設定の関連付け。"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Optional

from PyQt5 import QtCore, QtWidgets
from icart_bringup.record_paths import site_record_root

from ..core.console_core import ConsoleCore
from ..core.launch_profile import automatic_bag_enabled
from ..core.snapshot_model import ConsoleSnapshot
from ..utils import NodeLaunchStatus
from .widgets.bag_card import BagCard
from .widgets.survey_card import SurveyCard


class RecordingTab(QtWidgets.QWidget):
    """記録の状態・保存先・操作を1ページで管理する。解析自体は外部へ依頼する。"""

    rtk_analysis_requested = QtCore.pyqtSignal(str)

    def __init__(self, parent=None, *, core: Optional[ConsoleCore] = None):
        super().__init__(parent)
        self._core = core
        self._snapshot = ConsoleSnapshot()
        self._automatic = False
        self._site = ''
        self._context_error = ''
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(20, 20, 20, 20)
        guide = QtWidgets.QLabel(
            'センサログを記録する\n起動・設定で場所と構成を選択 → 運行でノード起動 → '
            '記録開始 → 停車後に停止・保存')
        guide.setWordWrap(True)
        layout.addWidget(guide)
        self.bag_card = BagCard()
        layout.addWidget(self.bag_card)
        self.rtk_analysis_button = QtWidgets.QPushButton('保存ログのRTK評価…')
        self.rtk_analysis_button.clicked.connect(self._request_rtk_analysis)
        layout.addWidget(self.rtk_analysis_button)
        self.survey_card = SurveyCard()
        layout.addWidget(self.survey_card)
        layout.addStretch(1)
        if core is not None:
            self.bag_card.start_requested.connect(self.start_bag)
            self.bag_card.stop_requested.connect(self.stop_bag)
            self.survey_card.command_requested.connect(core.send_survey_command)

    def set_recording_mode(self, environment: str, drive_mode: str, site: str) -> None:
        self._automatic = environment == '実機' and drive_mode == 'ログ記録'
        self._site = site
        self._update_destination()

    def _update_destination(self) -> None:
        if not self._automatic:
            self.bag_card.set_automatic_directory(None)
            return
        survey = self._snapshot.survey_state
        if survey.get('connected') and survey.get('directory'):
            directory = str(Path(survey['directory']).parent / 'bags')
        else:
            try:
                directory = str(site_record_root(self._site) / '日時（起動時に作成）' / 'bags')
            except ValueError:
                directory = '場所を選択し、ログ記録用ノードを起動すると自動設定されます'
        self.bag_card.set_automatic_directory(directory)

    def start_bag(self, directory: str) -> None:
        if self._core is None:
            return
        current = self._core.build_snapshot()
        if self._automatic_launch_active(current):
            self.bag_card.status.setText('自動記録を行う自律走行構成の起動中は、追加の記録を開始できません')
            return
        self._context_error = ''
        recorder = self._core.bag_recorder
        if self._automatic:
            # 表示時点から接続状態が変わっている場合も、開始時の状態で確認する。
            survey = current.survey_state
            session = Path(survey.get('directory', '')).parent / 'session'
            if not survey.get('connected') or not (session / 'session.yaml').is_file():
                self.bag_card.status.setText('ログ記録用ノードの起動と接続を待ってください')
                return
            try:
                if recorder.start(str(session.parent / 'bags')):
                    state = recorder.snapshot()
                    Path(state.output + '.context.json').write_text(json.dumps(
                        dict(session=str(session), bag=state.output), ensure_ascii=False, indent=2))
            except OSError as error:
                # 関連付けだけが失敗しても、進行中の記録を停止・保存できるようにする。
                self._context_error = '記録設定の関連付けを保存できません：' + str(error)
        else:
            recorder.start(directory)
        self._update_bag_state(recorder.snapshot())

    def stop_bag(self) -> None:
        if self._core is None:
            return
        self._core.bag_recorder.stop()
        self._update_bag_state(self._core.bag_recorder.snapshot())

    def _update_bag_state(self, state) -> None:
        self.bag_card.update_state(state)
        if self._automatic_launch_active(self._snapshot):
            self.bag_card.start_button.setEnabled(False)
            if state.state not in ('STARTING', 'RECORDING', 'STOPPING'):
                self.bag_card.status.setText('自律走行構成が自動記録を担当します（状態は起動ログで確認）')
        if self._context_error:
            self.bag_card.output.setText(self._context_error)
        self.rtk_analysis_button.setEnabled(state.state not in ('STARTING', 'RECORDING', 'STOPPING'))

    @staticmethod
    def _automatic_launch_active(snapshot: ConsoleSnapshot) -> bool:
        return any(
            state.status in (NodeLaunchStatus.STARTING, NodeLaunchStatus.RUNNING, NodeLaunchStatus.STOPPING)
            and automatic_bag_enabled(profile_id, state.override_inputs)
            for profile_id, state in snapshot.launch_profiles.items()
        )

    def update_snapshot(self, snapshot: ConsoleSnapshot) -> None:
        self._snapshot = snapshot
        self._update_bag_state(snapshot.bag_state)
        self.survey_card.update_state(snapshot.survey_state)
        self._update_destination()

    def _request_rtk_analysis(self) -> None:
        bag = self._snapshot.bag_state
        self.rtk_analysis_requested.emit(bag.output if bag.state == 'SAVED' else '')
