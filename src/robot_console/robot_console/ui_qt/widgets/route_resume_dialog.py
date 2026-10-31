"""近傍WPの選択、開始点設定、明示的な走行開始。"""
from datetime import datetime, timezone
from PyQt5 import QtCore, QtWidgets
from robot_console.core.freshness import FreshnessLevel
from robot_console.core.icp_readiness import icp_ready, requires_icp
from robot_console.core.nearby_waypoints import nearby_waypoints, heading_text
from robot_console.core.snapshot_model import ConsoleSnapshot, TargetView
from .map_view import MapView
from .nearby_route_map import NearbyRouteMap


class RouteResumeDialog(QtWidgets.QDialog):
    select_start_requested = QtCore.pyqtSignal(int, int)
    start_requested = QtCore.pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle('近くのウェイポイントから再開')
        self.resize(1120, 680)
        self.snapshot = ConsoleSnapshot()
        self.selected = None
        self.version = None
        self.candidates = []
        self._requested_index = None
        self._awaiting_result = False
        self._started = False
        layout = QtWidgets.QVBoxLayout(self)
        guide = QtWidgets.QLabel('① 手動モードで停止 → ② 地図と進行方向を確認して候補を選択 → ③ 開始点を設定 → ④ 自律モードで走行開始\n'
            '選択点より前の区間は走行しません。現在位置から選択点までは通常の追従制御で向かいます。')
        guide.setWordWrap(True)
        layout.addWidget(guide)
        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel('候補の範囲'))
        self.radius = QtWidgets.QComboBox()
        for distance in (10, 20, 30):
            self.radius.addItem(f'{distance} m以内', distance)
        self.radius.setCurrentIndex(2)
        self.radius.currentIndexChanged.connect(lambda: self.update_snapshot(self.snapshot))
        controls.addWidget(self.radius)
        self.count = QtWidgets.QSpinBox()
        self.count.setRange(3, 30)
        self.count.setValue(8)
        self.count.setSuffix(' 候補')
        self.count.valueChanged.connect(lambda: self.update_snapshot(self.snapshot))
        controls.addWidget(self.count)
        controls.addStretch()
        layout.addLayout(controls)
        row = QtWidgets.QHBoxLayout()
        self.table = QtWidgets.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(['WP番号・名前', '距離', '進行方向', '属性'])
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.itemSelectionChanged.connect(self._selection_changed)
        self.table.setMinimumWidth(440)
        row.addWidget(self.table, 5)
        self.maps = QtWidgets.QTabWidget()
        self.local_map = NearbyRouteMap()
        self.local_map.waypoint_selected.connect(self.select_index)
        self.map_view = MapView()
        self.maps.addTab(self.map_view, '周辺地図（オンライン）')
        self.maps.addTab(self.local_map, '経路図（オフライン）')
        row.addWidget(self.maps, 6)
        layout.addLayout(row, 1)
        self.details = QtWidgets.QLabel('候補を選択してください。')
        self.details.setWordWrap(True)
        layout.addWidget(self.details)
        self.status = QtWidgets.QLabel('車体が停止していることを確認してから開始点を設定してください。')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        buttons = QtWidgets.QHBoxLayout()
        self.apply_button = QtWidgets.QPushButton('選択した開始点を設定')
        self.apply_button.setEnabled(False)
        self.apply_button.clicked.connect(self._apply)
        self.start_button = QtWidgets.QPushButton('走行開始')
        self.start_button.setEnabled(False)
        self.start_button.clicked.connect(self._start)
        close = QtWidgets.QPushButton('閉じる')
        close.clicked.connect(self.close)
        for button in (self.apply_button, self.start_button, close):
            button.setMinimumHeight(42)
            buttons.addWidget(button)
        layout.addLayout(buttons)

    def update_snapshot(self, snapshot):
        self.snapshot = snapshot
        route = snapshot.route_state
        if self.version != route.geometry_version:
            self.selected = None
            self.version = route.geometry_version
        self.candidates = nearby_waypoints(route, snapshot.localization_state,
                                            self.radius.currentData(), self.count.value())
        if self.selected not in [c.index for c in self.candidates]:
            self.selected = None
        result = snapshot.route_resume
        if (self.selected is None and result.get('success') and result.get('version') == self.version
                and result.get('index') == self._requested_index
                and self._requested_index in [c.index for c in self.candidates]):
            self.selected = self._requested_index
        self.table.blockSignals(True)
        self.table.setRowCount(len(self.candidates))
        for row, c in enumerate(self.candidates):
            wp = route.waypoints[c.index]
            values = (f'#{c.index} {wp.label}', f'{c.distance_m:.2f} m',
                      heading_text(c.heading_deg, snapshot.localization_state.yaw_deg), c.attributes)
            for col, value in enumerate(values):
                item = QtWidgets.QTableWidgetItem(value)
                item.setData(QtCore.Qt.UserRole, c.index)
                self.table.setItem(row, col, item)
            if c.index == self.selected:
                self.table.selectRow(row)
        self.table.blockSignals(False)
        self._update_map()
        pending = snapshot.route_resume.get('pending', False)
        self.apply_button.setEnabled(self.selected is not None and not pending and not self._awaiting_result)
        if pending:
            self._awaiting_result = False
        result = snapshot.route_resume
        if self._requested_index is not None and result.get('index') == self._requested_index:
            if not pending and 'success' in result:
                self._awaiting_result = False
            text = result.get('message', '')
            if result.get('success') and not self._ready_to_start() and not self._started:
                text += '\n走行側の開始待ち状態を確認中です。ルート変更・位置欠落時は再選択してください。'
            self.status.setText(text)
        self.start_button.setEnabled(self._ready_to_start())
        self.start_button.setText(f'走行開始（#{self._requested_index}）'
                                 if self._ready_to_start() else '走行開始')
        if not self.candidates:
            self.details.setText('範囲内の候補がありません。自己位置・座標系・配信ルートの受信と範囲を確認してください。')

    def _ready_to_start(self):
        s = self.snapshot
        result, follower = s.route_resume, s.follower_state
        age = ((datetime.now(timezone.utc) - follower.updated_at).total_seconds()
               if follower.updated_at else float('inf'))
        if requires_icp(s.launch_profiles, s.icp_status) and not icp_ready(s.icp_status):
            return False
        return bool(not self._started and not self._awaiting_result and not result.get('pending')
                    and self.selected == self._requested_index
                    and result.get('success') and result.get('index') == self._requested_index
                    and result.get('version') == follower.route_version == s.route_state.geometry_version
                    and s.route_state.geometry_version == s.route_state.route_version
                    and follower.active_waypoint_index == self._requested_index
                    and follower.state.upper() == 'IDLE' and 0 <= age <= 1.0
                    and s.localization_state.enu_freshness == FreshnessLevel.OK)

    def select_index(self, index):
        for row, c in enumerate(self.candidates):
            if c.index == index:
                self.table.selectRow(row)
                return

    def _selection_changed(self):
        items = self.table.selectedItems()
        self.selected = items[0].data(QtCore.Qt.UserRole) if items else None
        self.apply_button.setEnabled(self.selected is not None and not self.snapshot.route_resume.get('pending')
                                     and not self._awaiting_result)
        self.start_button.setEnabled(self._ready_to_start())
        self._update_map()

    def _update_map(self):
        self.local_map.set_scene(self.snapshot, self.candidates, self.selected, self.radius.currentData())
        self.map_view.update_route(self.snapshot.route_state)
        self.map_view.update_map(self.snapshot.localization_state, TargetView())
        self.map_view.update_nearby(self.snapshot.route_state, self.snapshot.localization_state,
                                   self.candidates, self.selected)
        if self.selected is not None:
            c = next(c for c in self.candidates if c.index == self.selected)
            wp = self.snapshot.route_state.waypoints[c.index]
            self.details.setText(f'選択：#{c.index} {wp.label}　距離 {c.distance_m:.2f} m　{c.attributes}\n'
                                 '橙：選択点と進行方向／緑：候補／水色：現在位置。接続先までの通行可否を確認してください。')

    def _apply(self):
        if self.selected is None or not self.apply_button.isEnabled():
            return
        self._requested_index = self.selected
        self._awaiting_result = True
        self._started = False
        self.apply_button.setEnabled(False)
        self.start_button.setEnabled(False)
        self.status.setText('開始点を設定中…')
        self.select_start_requested.emit(self.version, self.selected)

    def _start(self):
        if self._ready_to_start():
            self._started = True
            self.start_button.setEnabled(False)
            self.start_requested.emit(True)
            self.status.setText('走行開始を送信しました。自律モードと走行状態を確認してください。')
