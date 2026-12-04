"""ダッシュボードタブ。

走行前確認と走行中監視の主画面。
運行状態の詳細確認と手動介入操作をこのタブへ集約し、共通ステータスバーは設けない。
`update_snapshot(ConsoleSnapshot)` を通じて `robot_console.core` が生成するSnapshotの
みを参照し、ROSメッセージ型を直接解釈しない。
"""

from __future__ import annotations

from ..core.gnss_display import ntrip_summary, FRESH
from ..core.freshness import FreshnessLevel

import math
from typing import Optional

from PyQt5 import QtWidgets

from robot_console.core.route_adapter import traveled_waypoint_count
from robot_console.core.snapshot_model import ConsoleSnapshot

from .widgets.color_rules import freshness_color, phase_color, rtk_state_color, ntrip_color, severity_color
from .widgets.event_banner_card import EventBannerCard, sort_by_priority
from .widgets.launch_control_card import LaunchControlCard
from .widgets.manual_ops_card import ManualInputCard, ManualOpsCard
from .widgets.node_health_card import NodeHealthCard
from .widgets.status_card import StatusCard, set_label_color
from .widgets.bag_card import LABELS as BAG_LABELS
from .widgets.layout import make_scrollable
from .widgets.typography import PHASE_STATUS_FONT_POINT_SIZE
from .widgets.driving_status_card import DrivingStatusCard


class DashboardTab(QtWidgets.QWidget):
    """走行前確認・走行中監視の主画面。"""

    def __init__(self, parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__(parent)

        self._build_phase_header()
        self.launch_control_card = LaunchControlCard()
        self.route_follower_card = self._build_route_follower_card()
        self.drive_cmd_vel_card = self._build_drive_cmd_vel_card()
        self.gps_pose_card = self._build_gps_pose_card()
        self.event_banner_card = EventBannerCard()
        self.manual_ops_card = ManualOpsCard()
        self.driving_status_card = DrivingStatusCard()
        self.node_health_card = NodeHealthCard()
        self.manual_input_card = ManualInputCard()
        # 操作と主要状態は常設し、詳細診断・試験入力は右側で切り替える。
        self.gnss_dropout_alert = QtWidgets.QLabel()
        self.gnss_dropout_alert.setWordWrap(True)
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(16, 6, 16, 6)
        outer.setSpacing(4)
        outer.addWidget(self.gnss_dropout_alert)
        outer.addWidget(self._phase_header_group)

        metrics = QtWidgets.QHBoxLayout()
        self._speed_metric = self._metric(metrics, '出力速度指令', '受信待ち')
        self._route_metric = self._metric(metrics, 'ルート進捗', 'ルート未受信')
        self._pose_metric = self._metric(metrics, '自己位置', '未受信')
        self._bag_metric = self._metric(metrics, 'センサログ', '停止中')
        outer.addLayout(metrics)

        # 走行操作と試験入力は独立した部品として配置する。
        self.detail_tabs = QtWidgets.QTabWidget()
        system = QtWidgets.QWidget()
        system_layout = QtWidgets.QVBoxLayout(system)
        system_layout.setContentsMargins(4, 4, 4, 4)
        system_layout.addWidget(self.launch_control_card)
        system_layout.addWidget(self.node_health_card, 1)
        make_scrollable(system)
        self.detail_tabs.addTab(system, 'ノード操作・状態')
        events = QtWidgets.QWidget()
        event_layout = QtWidgets.QVBoxLayout(events)
        event_layout.addWidget(self.event_banner_card)
        make_scrollable(events)
        self.detail_tabs.addTab(events, 'イベント')
        diagnostics = QtWidgets.QWidget()
        diagnostic_layout = QtWidgets.QVBoxLayout(diagnostics)
        for card in (self.route_follower_card, self.drive_cmd_vel_card, self.gps_pose_card):
            diagnostic_layout.addWidget(card)
        make_scrollable(diagnostics)
        self.detail_tabs.addTab(diagnostics, '詳細診断')
        inputs = QtWidgets.QWidget()
        input_layout = QtWidgets.QVBoxLayout(inputs)
        notice = QtWidgets.QLabel('試験用の入力を実トピックへ送信します。送信先の実行環境を確認してください。')
        notice.setWordWrap(True)
        input_layout.addWidget(notice)
        input_layout.addWidget(self.manual_input_card)
        make_scrollable(inputs)
        self.detail_tabs.addTab(inputs, '手動入力')
        body = QtWidgets.QHBoxLayout()
        self.manual_ops_card.setMinimumWidth(410)
        body.addWidget(self.manual_ops_card, 2)
        status_column = QtWidgets.QVBoxLayout()
        status_column.addWidget(self.driving_status_card)
        self.detail_tabs.setMinimumHeight(80)
        self.detail_tabs.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Ignored)
        status_column.addWidget(self.detail_tabs, 1)
        body.addLayout(status_column, 3)
        outer.addLayout(body, 1)

        self.update_snapshot(ConsoleSnapshot())

    def _metric(self, row, title, value):
        card = QtWidgets.QGroupBox(title)
        layout = QtWidgets.QVBoxLayout(card)
        label = QtWidgets.QLabel(value)
        label.setProperty('metric', True)
        label.setMinimumWidth(0)
        label.setWordWrap(True)
        layout.addWidget(label)
        row.addWidget(card, 1)
        return label

    def _build_phase_header(self) -> None:
        self._phase_header_group = QtWidgets.QGroupBox('運行状態')
        self._phase_label = QtWidgets.QLabel('-')
        font = self._phase_label.font()
        font.setPointSize(PHASE_STATUS_FONT_POINT_SIZE)
        font.setBold(True)
        self._phase_label.setFont(font)
        self._environment_label = QtWidgets.QLabel('-')
        self._progress_label = QtWidgets.QLabel('-')
        self._waypoint_label = QtWidgets.QLabel('-')
        self._manual_start_label = QtWidgets.QLabel('-')
        self._pause_reason_label = QtWidgets.QLabel('-')
        self._top_event_label = QtWidgets.QLabel('-')
        self._pause_reason_label.setWordWrap(True)
        self._top_event_label.setWordWrap(True)
        self._environment_label.setProperty('muted', True)
        layout = QtWidgets.QGridLayout(self._phase_header_group)
        layout.setContentsMargins(9, 4, 9, 4)
        layout.addWidget(self._phase_label, 0, 0, 2, 1)
        layout.addWidget(self._environment_label, 0, 1)
        layout.addWidget(self._pause_reason_label, 0, 2)
        layout.addWidget(self._top_event_label, 1, 1, 1, 2)
        layout.setColumnStretch(2, 1)
        # 詳細値は診断カードと進捗メトリクスで表示する。
        for label in (self._progress_label, self._waypoint_label, self._manual_start_label):
            label.setParent(self._phase_header_group)
            label.hide()

    # ---------- Route / Followerカード（6.4節） ----------
    def _build_route_follower_card(self) -> StatusCard:
        card = StatusCard('経路・追従')
        self._route_state_label = card.add_value_row('route_manager 状態')
        self._route_version_label = card.add_value_row('route_version')
        self._route_decision_label = card.add_value_row('最終decision')
        self._route_replan_reason_label = card.add_value_row('再計画理由')
        self._follower_state_label = card.add_value_row('route_follower 状態')
        self._follower_waypoint_label = card.add_value_row('現在waypoint')
        self._follower_stagnation_label = card.add_value_row('滞留理由')
        self._route_progress_label = card.add_value_row('進捗')
        self._target_distance_label = card.add_value_row('目標距離')
        return card

    # ---------- Drive / CmdVelカード（6.5節） ----------
    def _build_drive_cmd_vel_card(self) -> StatusCard:
        card = StatusCard('駆動・速度指令')
        self._drive_mode_label = card.add_value_row('drive mode')
        self._drive_output_source_label = card.add_value_row('output source')
        self._drive_auto_resume_label = card.add_value_row('auto resume pending')
        self._cmd_vel_label = card.add_value_row('cmd_vel')
        self._cmd_vel_autonomous_label = card.add_value_row('cmd_vel/autonomous')
        self._odom_label = card.add_value_row('odom')
        return card

    # ---------- GPS / Poseカード（6.6節） ----------
    def _build_gps_pose_card(self) -> StatusCard:
        card = StatusCard('測位・自己位置')
        self._ntrip_label = card.add_value_row('基地局 / RTCM')
        self._ntrip_mount_label = card.add_value_row('接続マウント')
        self._gps_rtk_label = card.add_value_row('RTK')
        self._gps_satellites_label = card.add_value_row('Satellites')
        self._gps_hdop_label = card.add_value_row('HDOP')
        self._gps_correction_label = card.add_value_row('Correction')
        self._gps_rtcm_label = card.add_value_row('RTCM')
        self._gps_heading_label = card.add_value_row('GNSS heading（北CW）')
        self._fusion_heading_label = card.add_value_row('融合yaw（map CCW）')
        self._fusion_quality_label = card.add_value_row('融合品質 / 基準距離')
        self._localization_source_label = card.add_value_row('Localization source')
        self._pose_freshness_label = card.add_value_row('Pose freshness')
        return card

    # ---------- Snapshot反映 ----------
    def update_snapshot(self, snapshot: ConsoleSnapshot) -> None:
        """`ConsoleSnapshot` の内容を各カードへ反映する。"""

        self._update_metrics(snapshot)
        self._update_phase_header(snapshot)
        self._update_route_follower_card(snapshot)
        self._update_drive_cmd_vel_card(snapshot)
        self._update_gps_pose_card(snapshot)
        self.event_banner_card.update_snapshot(snapshot.event_banners)
        self.manual_ops_card.update_snapshot(snapshot.manual_controls)
        self.driving_status_card.update_snapshot(snapshot)
        self.manual_input_card.update_snapshot(snapshot.manual_controls)
        self.manual_ops_card.update_localization_check(snapshot)
        self.manual_ops_card.update_task_a_recovery(snapshot)
        self.node_health_card.update_snapshot(snapshot.health)

    def _update_metrics(self, snapshot):
        drive = snapshot.drive_mode_state
        self._speed_metric.setText(f'{drive.cmd_vel_linear_mps:.2f} m/s'
                                  if drive.cmd_vel_freshness == FreshnessLevel.OK
                                  else FRESH[drive.cmd_vel_freshness])
        set_label_color(self._speed_metric, freshness_color(drive.cmd_vel_freshness))
        route = snapshot.route_state
        self._route_metric.setText(f'{traveled_waypoint_count(route)} / {route.total_waypoints} 点'
                                  if route.total_waypoints else 'ルート未受信')
        operation = snapshot.operation_state
        self._route_metric.setToolTip(
            f'{operation.current_waypoint or "—"} → {operation.next_waypoint or "—"}')
        loc = snapshot.localization_state
        self._pose_metric.setText(('受信中' if loc.freshness == FreshnessLevel.OK else FRESH[loc.freshness]))
        self._pose_metric.setToolTip('自己位置の受信状態。精度の保証ではありません。入力元：' + loc.source)
        set_label_color(self._pose_metric, freshness_color(loc.freshness))
        bag = snapshot.bag_state
        self._bag_metric.setText(BAG_LABELS.get(bag.state, bag.state))
        self._bag_metric.setToolTip(bag.output or bag.message)
        set_label_color(self._bag_metric, '#b91c1c' if bag.state in ('RECORDING', 'ERROR') else '#203047')

    def _update_phase_header(self, snapshot: ConsoleSnapshot) -> None:
        operation = snapshot.operation_state
        self._environment_label.setText(f'{operation.environment} / {operation.drive_mode}' if operation.environment != 'unknown' else '状態受信待ち')
        self._phase_label.setText(operation.phase)
        set_label_color(self._phase_label, phase_color(operation.phase))
        self._progress_label.setText(f'{operation.route_progress * 100.0:.1f}%')
        self._waypoint_label.setText(
            f'{operation.current_waypoint or "-"} -> {operation.next_waypoint or "-"}'
        )
        self._manual_start_label.setText(str(operation.manual_start))
        self._pause_reason_label.setText('停止理由：' + (operation.pause_reason or '—'))

        ordered_events = sort_by_priority(snapshot.event_banners)
        self._top_event_label.setText(ordered_events[0].message if ordered_events else '通知なし')
        set_label_color(self._top_event_label, severity_color(ordered_events[0].severity) if ordered_events else '#62758a')

    def _update_route_follower_card(self, snapshot: ConsoleSnapshot) -> None:
        route = snapshot.route_state
        follower = snapshot.follower_state
        target = snapshot.target_state

        self._route_state_label.setText(route.state)
        self._route_version_label.setText(str(route.route_version))
        self._route_decision_label.setText(route.last_decision or '-')
        self._route_replan_reason_label.setText(route.last_replan_reason or '-')
        self._follower_state_label.setText(follower.state)
        self._follower_waypoint_label.setText(
            f'{follower.active_waypoint_label or "-"} (#{follower.active_waypoint_index})'
        )
        self._follower_stagnation_label.setText(follower.stagnation_reason or '-')
        self._route_progress_label.setText(
            f'{traveled_waypoint_count(route)}/{route.total_waypoints} '
            f'({route.progress_ratio * 100.0:.1f}%)'
        )
        arrival_text = ('判定情報なし' if target.arrival_threshold_m is None else
                        '到達' if target.within_arrival_threshold else '未到達')
        distance = (f'{target.distance_m:.2f} m' if target.freshness == FreshnessLevel.OK
                    and target.distance_m is not None and math.isfinite(target.distance_m)
                    else FRESH[target.freshness] if target.freshness != FreshnessLevel.OK else '未算出')
        self._target_distance_label.setText(f'{distance}（到達：{arrival_text}）')
        set_label_color(self._target_distance_label, freshness_color(target.freshness))

    def _update_drive_cmd_vel_card(self, snapshot: ConsoleSnapshot) -> None:
        drive = snapshot.drive_mode_state
        self._drive_mode_label.setText(drive.mode)
        self._drive_output_source_label.setText(drive.output_source or '-')
        self._drive_auto_resume_label.setText(str(drive.auto_resume_pending))
        self._cmd_vel_label.setText(
            f'{drive.cmd_vel_linear_mps:.2f} m/s / {drive.cmd_vel_angular_dps:.1f} deg/s'
            if drive.cmd_vel_freshness == FreshnessLevel.OK else FRESH[drive.cmd_vel_freshness]
        )
        set_label_color(self._cmd_vel_label, freshness_color(drive.cmd_vel_freshness))
        if drive.cmd_vel_autonomous_linear_mps is None:
            self._cmd_vel_autonomous_label.setText('-')
        else:
            self._cmd_vel_autonomous_label.setText(
                f'{drive.cmd_vel_autonomous_linear_mps:.2f} m/s / '
                f'{drive.cmd_vel_autonomous_angular_dps:.1f} deg/s'
            )
        self._odom_label.setText(drive.odom_topic or '-')
        set_label_color(self._odom_label, freshness_color(drive.odom_freshness))

    def _update_gps_pose_card(self, snapshot: ConsoleSnapshot) -> None:
        gps = snapshot.gps_state
        localization = snapshot.localization_state

        ntrip = snapshot.ntrip_state
        self._ntrip_label.setText(ntrip_summary(ntrip))
        set_label_color(self._ntrip_label, ntrip_color(ntrip))
        self._ntrip_mount_label.setText(ntrip.mountpoint or '—')
        self._gps_rtk_label.setText(gps.rtk_state if gps.status_freshness == FreshnessLevel.OK
                                    else FRESH[gps.status_freshness])
        set_label_color(self._gps_rtk_label, rtk_state_color(gps.rtk_state, gps.status_freshness))
        self._gps_satellites_label.setText(f'{gps.num_satellites} sat')
        self._gps_hdop_label.setText(f'{gps.hdop:.2f}')
        self._gps_correction_label.setText(f'{gps.correction_age_s:.2f} s')
        self._gps_rtcm_label.setText(f'{gps.rtcm_bytes_received} B')
        self._gps_heading_label.setText(
            f'{gps.heading_deg:.1f} deg +/- {gps.heading_stddev_deg:.2f}'
        )
        if gps.status_freshness == FreshnessLevel.UNKNOWN:
            for label in (self._gps_satellites_label, self._gps_hdop_label,
                          self._gps_correction_label, self._gps_rtcm_label, self._gps_heading_label):
                label.setText('—')
        dropout = snapshot.gnss_dropout_state
        stale = dropout.freshness.value in ('STALE', 'LOST')
        self.gnss_dropout_alert.setVisible(dropout.active or stale)
        self.gnss_dropout_alert.setText(
            'GNSS途絶模擬：状態未確認（通知が途絶えています）' if stale else
            'GNSS途絶模擬中 — R1を離すと解除 / 融合へのGNSS位置・方位入力を遮断')
        self.gnss_dropout_alert.setStyleSheet(
            'background:#fff3cd;color:#664d03;padding:8px;font-size:16px;font-weight:bold;' if stale else
            'background:#b91c1c;color:white;padding:8px;font-size:16px;font-weight:bold;')
        fusion = snapshot.fusion_state
        fusion_mode = {'WAIT_INITIAL_FIX': '初期FIX待ち',
                       'WAIT_GRAVITY_ALIGNMENT': '水平基準待ち（約2秒静止）'}.get(fusion.mode, fusion.mode)
        self._fusion_heading_label.setText(
            '-' if fusion.yaw_deg is None else
            f'{fusion.yaw_deg:.1f}° / 推定σ {fusion.heading_sigma_deg:.2f}°')
        self._fusion_quality_label.setText(
            f'{fusion_mode} / {fusion.freshness.value}' if fusion.baseline_m is None else
            f'{fusion_mode} / {fusion.baseline_m*1000:.1f} mm / {fusion.freshness.value}')
        set_label_color(self._fusion_quality_label, freshness_color(fusion.freshness))
        self._localization_source_label.setText(localization.source)
        self._pose_freshness_label.setText(localization.freshness.value)
        set_label_color(self._pose_freshness_label, freshness_color(localization.freshness))
