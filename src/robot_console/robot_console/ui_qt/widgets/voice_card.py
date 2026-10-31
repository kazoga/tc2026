"""任意起動の日本語音声案内。走行制御への操作は持たない。"""
import time
from PyQt5 import QtCore, QtWidgets

from ...utils import NodeLaunchStatus


class VoiceCard(QtWidgets.QGroupBox):
    start_requested = QtCore.pyqtSignal()
    stop_requested = QtCore.pyqtSignal()
    command_requested = QtCore.pyqtSignal(str)

    def __init__(self):
        super().__init__('日本語音声案内')
        base_font = self.font()
        base_font.setPointSize(18)
        self.setFont(base_font)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setSpacing(24)
        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setTextFormat(QtCore.Qt.PlainText)
        font = self.status.font()
        font.setPointSize(24)
        self.status.setFont(font)
        layout.addWidget(self.status)
        description = QtWidgets.QLabel(
            '操作者と周囲の歩行者へ、停止・回避・再開などを短い日本語で案内します。\n'
            '回避はロボットから見た左右と、およその横移動距離を伝えます。')
        description.setWordWrap(True)
        layout.addWidget(description)
        row = QtWidgets.QHBoxLayout()
        self.start = QtWidgets.QPushButton('音声案内を起動')
        self.stop = QtWidgets.QPushButton('音声案内を停止')
        self.test = QtWidgets.QPushButton('音声テスト')
        for button in (self.start, self.stop, self.test):
            button.setMinimumHeight(72)
            row.addWidget(button)
        layout.addLayout(row)
        self.waypoints = QtWidgets.QCheckBox('ウェイポイント番号を読み上げる')
        self.waypoints.setMinimumHeight(60)
        layout.addWidget(self.waypoints)
        hint = QtWidgets.QLabel('例：「12」「13」／走行中でも切り替えられます。初期値はOFFです。')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.last_text = QtWidgets.QLabel()
        self.last_text.setWordWrap(True)
        self.last_text.setTextFormat(QtCore.Qt.PlainText)
        layout.addWidget(self.last_text)
        self.error = QtWidgets.QLabel()
        self.error.setWordWrap(True)
        self.error.setTextFormat(QtCore.Qt.PlainText)
        self.error.setStyleSheet('color: #b91c1c;')
        layout.addWidget(self.error)
        self._pending_until = 0.
        self.start.clicked.connect(self.start_requested)
        self.stop.clicked.connect(self.stop_requested)
        self.test.clicked.connect(lambda: self.command_requested.emit('test'))
        self.waypoints.toggled.connect(self._toggle)
        self.update_state({})

    def _toggle(self, enabled):
        self._pending_until = time.monotonic() + 3.
        self.command_requested.emit('waypoints_on' if enabled else 'waypoints_off')

    def update_state(self, state, launch=None):
        connected = state.get('connected', False)
        status = getattr(launch, 'status', None)
        owned = status in (NodeLaunchStatus.STARTING, NodeLaunchStatus.RUNNING, NodeLaunchStatus.STOPPING)
        self.start.setEnabled(not connected and not owned)
        self.stop.setEnabled(owned and status != NodeLaunchStatus.STOPPING)
        self.test.setEnabled(connected and state.get('backend_ready', False)
                             and state.get('audio_enabled', True))
        if connected:
            label = '音声案内：出力エラー' if state.get('error') else '音声案内：稼働中'
            if not state.get('audio_enabled', True):
                label = '音声案内：無音で検証中'
            if time.monotonic() >= self._pending_until or state.get('announce_waypoints') == self.waypoints.isChecked():
                self._pending_until = 0.
                with QtCore.QSignalBlocker(self.waypoints):
                    self.waypoints.setChecked(bool(state.get('announce_waypoints', False)))
        else:
            label = '音声案内：接続待ち' if owned else '音声案内：停止中'
            if launch and time.monotonic() >= self._pending_until:
                with QtCore.QSignalBlocker(self.waypoints):
                    self.waypoints.setChecked(launch.override_inputs.get('announce_waypoints', 'false') == 'true')
        self.status.setText(label)
        playing = state.get('playing', '') if connected else ''
        last = state.get('last_text', '')
        self.last_text.setText('再生中：' + playing if playing else '最後の案内：' + (last or '—'))
        launch_error = getattr(launch, 'error_message', '') or ''
        self.error.setText(str(state.get('error', '') if connected else launch_error))
