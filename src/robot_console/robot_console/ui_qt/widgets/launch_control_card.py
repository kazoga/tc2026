"""起動・設定で準備したプランを表示し、一斉・個別の起動停止を通知する。

起動予定の唯一の実体はLaunchSettingsTabが管理する。画面はROSプロセスを
直接実行せず、pyqtSignalを通じてConsoleCoreへ操作を渡す。
"""

from __future__ import annotations

from typing import Dict, List, Optional

from PyQt5 import QtCore, QtWidgets

from robot_console.core.launch_profile import LaunchProfile

class LaunchControlCard(QtWidgets.QGroupBox):
    """適用済みの環境・作業と、一斉/個別の起動停止操作を提供するカード。"""

    launch_all_requested = QtCore.pyqtSignal(list)
    stop_all_requested = QtCore.pyqtSignal(list)
    launch_requested = QtCore.pyqtSignal(str)
    stop_requested = QtCore.pyqtSignal(str)

    def __init__(self, parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__('起動操作', parent)

        self._ordered_profile_ids: List[str] = []
        self._stop_profile_ids: List[str] = []

        self._node_combo = QtWidgets.QComboBox()
        self._node_combo.setMinimumWidth(220)

        launch_all_button = self.launch_all_button = QtWidgets.QPushButton('起動予定ノードを一斉起動')
        launch_all_button.clicked.connect(
            lambda: self.launch_all_requested.emit(list(self._ordered_profile_ids))
        )
        stop_all_button = self.stop_all_button = QtWidgets.QPushButton('起動中のノードを一斉停止')
        stop_all_button.clicked.connect(
            lambda: self.stop_all_requested.emit(list(self._stop_profile_ids))
        )
        launch_one_button = QtWidgets.QPushButton('選択ノードを起動')
        launch_one_button.clicked.connect(self._on_launch_selected_clicked)
        stop_one_button = QtWidgets.QPushButton('選択ノードを停止')
        stop_one_button.clicked.connect(self._on_stop_selected_clicked)

        individual_row = QtWidgets.QHBoxLayout()
        individual_row.addWidget(self._node_combo, 1)
        individual_row.addWidget(launch_one_button)
        individual_row.addWidget(stop_one_button)

        all_row = QtWidgets.QHBoxLayout()
        all_row.addWidget(launch_all_button)
        all_row.addWidget(stop_all_button)

        layout = QtWidgets.QVBoxLayout(self)
        self._plan_summary = QtWidgets.QLabel('起動・設定で構成を選択してください')
        self._plan_summary.setWordWrap(True)
        layout.addWidget(self._plan_summary)
        layout.addLayout(all_row)
        layout.addLayout(individual_row)

    def update_plan(
        self,
        *,
        environment: str,
        drive_mode: str,
        ordered_profile_ids: List[str],
        profiles_by_id: Dict[str, LaunchProfile],
        active_profile_ids: Optional[List[str]] = None,
    ) -> None:
        """起動・設定タブの業務モードと起動予定ノード一覧を反映する。"""

        self._ordered_profile_ids = list(ordered_profile_ids)
        self._plan_summary.setText(f'{environment} / {drive_mode}　起動予定 {len(ordered_profile_ids)} グループ')
        self.launch_all_button.setEnabled(bool(ordered_profile_ids))
        self._stop_profile_ids = list(dict.fromkeys([*ordered_profile_ids, *(active_profile_ids or [])]))
        self.stop_all_button.setEnabled(bool(self._stop_profile_ids))

        current = self._node_combo.currentData()
        self._node_combo.blockSignals(True)
        self._node_combo.clear()
        visible = self._ordered_profile_ids + [pid for pid in (active_profile_ids or [])
                                               if pid not in self._ordered_profile_ids]
        for profile_id in visible:
            profile = profiles_by_id.get(profile_id)
            label = profile.display_name if profile else profile_id
            if profile_id not in self._ordered_profile_ids:
                label += '（起動予定外・稼働中）'
            self._node_combo.addItem(label, profile_id)
        if current is not None:
            index = self._node_combo.findData(current)
            if index >= 0:
                self._node_combo.setCurrentIndex(index)
        self._node_combo.blockSignals(False)

    def _on_launch_selected_clicked(self) -> None:
        profile_id = self._node_combo.currentData()
        if profile_id:
            self.launch_requested.emit(profile_id)

    def _on_stop_selected_clicked(self) -> None:
        profile_id = self._node_combo.currentData()
        if profile_id:
            self.stop_requested.emit(profile_id)
