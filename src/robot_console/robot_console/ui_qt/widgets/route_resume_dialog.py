"""近傍または番号によるWP選択、開始点設定、明示的な走行開始。"""
from datetime import datetime, timezone
from PyQt5 import QtCore, QtWidgets
from robot_console.core.freshness import FreshnessLevel
from robot_console.core.icp_readiness import icp_ready, requires_icp
from robot_console.core.nearby_waypoints import nearby_waypoints, waypoint_by_index, heading_text
from robot_console.core.snapshot_model import ConsoleSnapshot, TargetView
from .map_view import MapView
from .nearby_route_map import NearbyRouteMap


MAX_START_DISTANCE_M = 100.0


class RouteResumeDialog(QtWidgets.QDialog):
    select_start_requested = QtCore.pyqtSignal(int, int)
    start_requested = QtCore.pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle('ウェイポイントを指定して走行開始・再開')
        self.resize(1120, 680)
        self.snapshot = ConsoleSnapshot()
        self.selected = None
        self.version = None
        self.candidates = []
        self._requested_index = None
        self._requested_version = None
        self._awaiting_result = False
        self._number_edited_since_request = False
        self._started = False
        self._number_index = None
        layout = QtWidgets.QVBoxLayout(self)
        guide = QtWidgets.QLabel('① 番号または地図で選択 → ② 開始点を設定 → ③ 反映・開始待ちを確認 → ④ 自律モードで走行開始\n'
            '選択点より前の区間は走行しません。現在位置から選択点までは通常の追従制御で向かいます。')
        guide.setWordWrap(True)
        layout.addWidget(guide)
        number_row = QtWidgets.QHBoxLayout()
        number_row.addWidget(QtWidgets.QLabel('開始WP番号'))
        self.number_input = QtWidgets.QLineEdit()
        self.number_input.setPlaceholderText('例：235（先頭は0）')
        self.number_input.setMaximumWidth(220)
        self.number_input.setMinimumHeight(36)
        self.number_input.returnPressed.connect(self._select_number)
        self.number_input.textEdited.connect(self._number_edited)
        number_row.addWidget(self.number_input)
        self.number_button = QtWidgets.QPushButton('この番号を選択')
        self.number_button.setMinimumHeight(40)
        self.number_button.setDefault(True)
        self.number_button.clicked.connect(self._select_number)
        number_row.addWidget(self.number_button)
        self.number_range = QtWidgets.QLabel('ルート受信待ち')
        self.number_range.setWordWrap(True)
        number_row.addWidget(self.number_range, 1)
        layout.addLayout(number_row)
        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel('候補の範囲'))
        self.radius = QtWidgets.QComboBox()
        for distance in (10, 20, 30, 50, 100):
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
        self.status = QtWidgets.QLabel('車輪が動いていても設定できます。設定後は自律追従が開始待ちになります。')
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
            button.setAutoDefault(False)
            button.setMinimumHeight(42)
            buttons.addWidget(button)
        layout.addLayout(buttons)

    def update_snapshot(self, snapshot):
        self.snapshot = snapshot
        route = snapshot.route_state
        result = snapshot.route_resume
        if self.version != route.geometry_version:
            self.selected = None
            own_result = (not self._number_edited_since_request
                          and self._matching_start_result(result) and result.get('version') == route.geometry_version
                          and self._requested_index == self._number_index)
            if not own_result:
                self._number_index = None
            self.version = route.geometry_version
        size = len(route.waypoints)
        self.number_range.setText(f'入力範囲：0〜{size-1}（先頭は0／ラベルとは別）' if size else
                                 'ルート未受信：「起動・設定」で走行系と経路設定を確認してください。')
        self.candidates = nearby_waypoints(route, snapshot.localization_state,
                                            self.radius.currentData(), self.count.value())
        if self._number_index is not None:
            numbered = waypoint_by_index(route, snapshot.localization_state, self._number_index)
            if numbered is not None and numbered.index not in [c.index for c in self.candidates]:
                self.candidates.append(numbered)
        if self.selected not in [c.index for c in self.candidates]:
            self.selected = None
        if (self.selected is None and not self._number_edited_since_request
                and self._matching_start_result(result) and result.get('version') == self.version
                and result.get('index') == self._requested_index
                and self._requested_index in [c.index for c in self.candidates]):
            self.selected = self._requested_index
        self.table.blockSignals(True)
        self.table.setRowCount(len(self.candidates))
        self.table.clearSelection()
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
        if pending:
            self._awaiting_result = False
        result = snapshot.route_resume
        if self._requested_index is not None and result.get('index') == self._requested_index:
            if not pending and ('success' in result and (
                    not result['success'] or self._matching_start_result(result)
                    or result.get('expected_version') == self._requested_version)):
                self._awaiting_result = False
            text = result.get('message', '')
            if result.get('success') and self._number_edited_since_request:
                text += '\n番号を選び直したため、開始点を再設定してください。'
            elif result.get('success') and not self._ready_to_start() and not self._started:
                text += '\n走行側の開始待ち状態を確認中です。ルート変更・位置欠落時は再選択してください。'
            if text:
                self.status.setText(text)
        self.apply_button.setEnabled(self._can_apply())
        self.start_button.setEnabled(self._ready_to_start())
        self.start_button.setText(f'走行開始（#{self._requested_index}）'
                                 if self._ready_to_start() else '走行開始')
        if not self.candidates:
            self.details.setText('範囲内の候補がありません。自己位置・座標系・配信ルートの受信と範囲を確認してください。')

    def focus_number(self):
        self.number_input.setFocus()
        self.number_input.selectAll()

    def _number_edited(self, _text):
        self._number_index = None
        self._number_edited_since_request = True
        self.selected = None
        self.table.clearSelection()
        self.apply_button.setEnabled(False)
        self.start_button.setEnabled(False)
        self.details.setText('番号を入力し、「この番号を選択」でラベル・距離・進行方向を確認してください。')

    def _select_number(self):
        text = self.number_input.text().strip()
        size = len(self.snapshot.route_state.waypoints)
        self._number_edited(text)
        if not size:
            self.status.setText('ルート未受信です。「起動・設定」で走行系の起動と経路設定を確認し、受信後にもう一度選択してください。')
            return
        if not text.isascii() or not text.isdecimal() or len(text) > 10 or not 0 <= int(text) < size:
            self.status.setText(f'WP番号は0〜{size-1}の整数を入力してください。先頭は0です。')
            return
        index = int(text)
        candidate = waypoint_by_index(self.snapshot.route_state, self.snapshot.localization_state, index)
        if candidate is None:
            self.status.setText('選択できません。自己位置・座標系・ルートの受信状態と、指定点の座標を確認してください。')
            return
        self._number_index = self.selected = index
        if self.snapshot.route_resume.get('pending') or self._awaiting_result:
            self.status.setText('番号を選択しました。開始点設定の応答待ちです。応答後に選択点を確認し、開始点を設定してください。')
        else:
            self.status.setText('選択点のラベル・距離・進行方向を確認して開始点を設定してください。設定後は自律追従が開始待ちになります。')
        self.update_snapshot(self.snapshot)

    def _can_apply(self):
        candidate = next((c for c in self.candidates if c.index == self.selected), None)
        return bool(candidate is not None and candidate.distance_m <= MAX_START_DISTANCE_M
                    and not self.snapshot.route_resume.get('pending') and not self._awaiting_result)

    def _matching_start_result(self, result):
        return bool(self._requested_version is not None and result.get('success')
                    and result.get('index') == self._requested_index
                    and result.get('version') == self._requested_version + 1)

    def _ready_to_start(self):
        s = self.snapshot
        result, follower = s.route_resume, s.follower_state
        age = ((datetime.now(timezone.utc) - follower.updated_at).total_seconds()
               if follower.updated_at else float('inf'))
        if requires_icp(s.launch_profiles, s.icp_status) and not icp_ready(s.icp_status):
            return False
        return bool(not self._started and not self._number_edited_since_request
                    and not self._awaiting_result and not result.get('pending')
                    and self._can_apply()
                    and self.selected == self._requested_index
                    and self._matching_start_result(result)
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
        if self.selected is not None:
            self.number_input.setText(str(self.selected))
        self.apply_button.setEnabled(self._can_apply())
        self.start_button.setEnabled(self._ready_to_start())
        self._update_map()

    def _update_map(self):
        selected = next((c for c in self.candidates if c.index == self.selected), None)
        map_radius = max(self.radius.currentData(),
                         min(MAX_START_DISTANCE_M, selected.distance_m + 2.) if selected else 0.)
        self.local_map.set_scene(self.snapshot, self.candidates, self.selected, map_radius)
        self.map_view.update_route(self.snapshot.route_state)
        self.map_view.update_map(self.snapshot.localization_state, TargetView())
        self.map_view.update_nearby(self.snapshot.route_state, self.snapshot.localization_state,
                                   self.candidates, self.selected)
        if self.selected is not None:
            c = next(c for c in self.candidates if c.index == self.selected)
            wp = self.snapshot.route_state.waypoints[c.index]
            self.details.setText(f'選択：#{c.index} {wp.label}　距離 {c.distance_m:.2f} m　{c.attributes}\n'
                                 '橙：選択点と進行方向／緑：候補／水色：現在位置。接続先までの通行可否を確認してください。')
            if c.distance_m > MAX_START_DISTANCE_M:
                self.details.setText(self.details.text() +
                                     f'\n開始点に設定できるのは現在位置から{MAX_START_DISTANCE_M:g} m以内です。')

    def _apply(self):
        if self.selected is None or not self.apply_button.isEnabled():
            return
        self._requested_index = self.selected
        self._requested_version = self.version
        self._number_edited_since_request = False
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
