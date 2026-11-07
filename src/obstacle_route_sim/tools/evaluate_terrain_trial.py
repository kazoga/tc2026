#!/usr/bin/env python3
"""Gazebo と既存走行スタックを期限付きで起動して真値軌跡を計測する."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import time

import yaml
import numpy as np
from ament_index_python.packages import get_package_share_directory
from lio_evaluation_core import evaluate_lio
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from tc_geo_msgs.msg import FusionState
from tc_route_msgs.msg import (AvoidanceStatus, FollowerState, ManagerStatus,
                               NavigationStatus, ObstacleAvoidanceHint, Route)
from rtk_gps_um982_msgs.msg import RtkStatus
from tf2_msgs.msg import TFMessage


def default_fastlio_config() -> Path:
    """ソース実行と通常 install の両方でパラメータを解決する."""
    local = Path(__file__).resolve().parents[1]/'params/fastlio_gazebo.yaml'
    if local.is_file():
        return local
    return Path(get_package_share_directory('obstacle_route_sim'))/'params/fastlio_gazebo.yaml'


class Monitor(Node):
    """真値と制御入力を独立計測する。sessionでは自己位置を配信しない."""

    def __init__(self, trial: dict, output: Path, dropout: float, gnss: bool = False,
                 *, session_mode: bool = False, localization_mode: str = 'gnss') -> None:
        super().__init__('terrain_trial_monitor', parameter_overrides=[
            Parameter('use_sim_time', value=session_mode)])
        self.trial = trial
        self.started = time.monotonic()
        self.dropout = dropout
        self.session_mode = session_mode
        self.gnss = gnss or session_mode
        self.localization_mode = localization_mode if session_mode else ('gnss' if gnss else 'truth')
        self.received = {}
        self.received_counts = {}
        self.issued = {}
        self.route = None
        self.follower = None
        self.navigation = None
        self.transitions = dict(route=[], follower=[], navigation=[], manager=[], avoidance=[],
                                sensor_health=[], icp_status=[])
        self.transition_keys = {}
        self.progress = {}
        self.stop_samples = []
        self.odom_lateral = self.odom_angular = 0.0
        self.manual_start_sent = None
        self.input_faults = []
        self.telemetry = (output/'telemetry.jsonl').open('w')
        self.gnss_count = 0
        self.rtk_states = {}
        self.lio_samples = []
        self.raw_lio_samples = []
        self.icp_status = None
        self.icp_state_counts = {}
        self.icp_state_wall_s = {}
        self.icp_last_observation = None
        self.icp_previous_correction_age = None
        self.icp_observed_correction_updates = 0
        self.icp_max_correction_age_s = None
        self.initial_pose_sent_ros_s = None
        self.imu_count = 0
        self.imu_first = None
        self.scan_metadata = None
        self.latest_scan = None
        self.blocked_scan = None
        self.hint_count = 0
        self.blocked_hint_count = 0
        self.create_subscription(Odometry, '/lio/odometry', self.on_lio, 10)
        if session_mode:
            self.create_subscription(Odometry, '/lio/odometry_raw', self.on_raw_lio, 10)
        self.create_subscription(Imu, '/sim/mid360/imu', self.on_imu, qos_profile_sensor_data)
        self.localization_errors = []
        self.counts = dict(pose=0, scan=0, points=0, cmd=0, odom=0)
        self.pose = None
        self.command = (0.0, 0.0)
        self.speed = 0.0
        self.max_speed = 0.0
        self.contact_events = 0
        self.contact_messages = 0
        self.finished = None
        self.finished_sim = None
        self.states = []
        self.samples = []
        self.last_write = 0.0
        self.stream = (output/'trajectory.csv').open('w', newline='')
        self.writer = csv.writer(self.stream)
        self.writer.writerow(['wall_s','sim_s','x','y','z','yaw','cmd_v','cmd_w','odom_v'])
        # センサによる自己位置推定試験では真値publisher自体を作らない。
        self.publisher = (None if self.gnss else self.create_publisher(
            PoseWithCovarianceStamped, '/localization/pose_enu', 10))
        self.create_subscription(TFMessage, '/truth', self.on_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/localization/pose_enu',
                                 self.on_localization, 10)
        self.create_subscription(RtkStatus, '/rtk_gps/rtk_status', self.on_rtk, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, '/ypspur_ros/odom', self.on_odom, 10)
        self.create_subscription(FollowerState, '/follower_state', self.on_state, 10)
        route_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Route, '/active_route', self.on_route, route_qos)
        self.create_subscription(NavigationStatus, '/navigation_status', self.on_navigation, 10)
        self.create_subscription(ManagerStatus, '/manager_status', self.on_manager, 10)
        self.create_subscription(AvoidanceStatus, '/avoidance_status', self.on_avoidance, 10)
        self.create_subscription(String, '/lio/alignment_status',
            lambda m: self.on_json_diagnostic(m, 'alignment_status', '/lio/alignment_status'), 10)
        self.create_subscription(FusionState, '/fusion/status', self.on_fusion_status, 10)
        if session_mode and self.localization_mode == 'icp':
            self.create_subscription(String, '/localization/icp_status', self.on_icp_status, 10)
        self.create_subscription(String, '/sim/gnss_profile_status',
            lambda m: self.on_json_diagnostic(m, 'gnss_profile_status',
                                              '/sim/gnss_profile_status'), 10)
        self.create_subscription(Contacts, '/body_contacts', self.on_contacts, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(ObstacleAvoidanceHint, '/obstacle_avoidance_hint',
                                 self.on_hint, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/mid360/livox/lidar/points',
                                 lambda m: self.count('points', m), qos_profile_sensor_data)

    @staticmethod
    def stamp_seconds(stamp) -> float:
        return stamp.sec + stamp.nanosec*1e-9

    def mark(self, key: str, message=None) -> None:
        """受信時刻と発行時刻を分け、停止したpublisherの値を使い回さない."""
        self.received[key] = time.monotonic()
        self.received_counts[key] = self.received_counts.get(key, 0)+1
        if message is not None and hasattr(message, 'header'):
            self.issued[key] = self.stamp_seconds(message.header.stamp)

    def fresh(self, key: str, timeout: float = 2.) -> bool:
        received = self.received.get(key)
        if received is None or time.monotonic()-received > timeout:
            return False
        if self.session_mode and key in self.issued:
            age = self.get_clock().now().nanoseconds*1e-9-self.issued[key]
            return -.1 <= age <= timeout
        return True

    def event(self, kind: str, payload: dict, key=None) -> None:
        entry = dict(wall_s=time.monotonic()-self.started,
                     ros_s=self.get_clock().now().nanoseconds*1e-9, **payload)
        self.telemetry.write(json.dumps(dict(kind=kind, **entry), ensure_ascii=False)+'\n')
        if key is not None and self.transition_keys.get(kind) != key:
            self.transitions[kind].append(entry)
            self.transition_keys[kind] = key
            self.telemetry.flush()

    def on_route(self, message: Route) -> None:
        self.mark('route', message)
        if self.route is None or self.route.version != message.version:
            self.finished = self.finished_sim = None
        self.route = message
        points = [dict(index=i, label=w.label, x=w.pose.position.x, y=w.pose.position.y,
                       left_open=w.left_open, right_open=w.right_open,
                       line_stop=w.line_stop, signal_stop=w.signal_stop)
                  for i, w in enumerate(message.waypoints)]
        self.event('route', dict(version=message.version, start_index=message.start_index,
                                require_manual_start=message.require_manual_start,
                                waypoints=points), key=message.version)

    def on_navigation(self, message: NavigationStatus) -> None:
        self.mark('navigation', message)
        self.navigation = message
        self.event('navigation', dict(state=message.state, reason=message.reason,
            commanded_linear_x=message.commanded_linear_x,
            commanded_angular_z=message.commanded_angular_z),
            key=(message.state, message.reason))

    def on_manager(self, message: ManagerStatus) -> None:
        self.mark('manager', message)
        self.event('manager', dict(state=message.state, decision=message.decision,
            cause=message.last_cause, version=message.route_version),
            key=(message.state, message.decision, message.last_cause, message.route_version))

    def on_avoidance(self, message: AvoidanceStatus) -> None:
        self.mark('avoidance', message)
        self.event('avoidance', dict(stamp=self.stamp_seconds(message.header.stamp),
            source=message.source, plan_id=message.plan_id, phase=message.phase,
            side=message.side, lateral_distance_m=message.lateral_distance_m,
            version=message.route_version, index=message.waypoint_index),
            key=(message.source, message.plan_id, message.phase))

    def diagnostic_sim_time(self) -> float | None:
        """sessionはROS時計、wall時計のterrainは直近の真値stampを併記する."""
        if self.session_mode:
            return self.get_clock().now().nanoseconds*1e-9
        return self.samples[-1][1] if self.samples else None

    def json_diagnostic_entry(self, message: String, topic: str) -> dict:
        """壊れたJSONも監視を終了せず、原文と解析エラーを記録する."""
        entry = dict(topic=topic, sim_s=self.diagnostic_sim_time())
        try:
            entry['payload'] = json.loads(message.data)
        except (ValueError, RecursionError) as exc:
            entry.update(payload=None, raw=message.data,
                         parse_error=f'{type(exc).__name__}: {exc}')
        return entry

    def on_json_diagnostic(self, message: String, kind: str, topic: str) -> None:
        """補助診断を記録し、走行評価の入力条件へ加えない."""
        self.mark(kind)
        entry = self.json_diagnostic_entry(message, topic)
        self.event(kind, entry)

    def on_icp_status(self, message: String) -> None:
        """初期照合済みかを観測し、補正採用とLIO予測の診断を保存する."""
        entry = self.json_diagnostic_entry(message, '/localization/icp_status')
        payload = entry['payload']
        valid = (isinstance(payload, dict)
                 and payload.get('state') in ('WAIT_INITIAL_POSE', 'INITIALIZING', 'NO_LIO',
                                              'ICP_TRACKING', 'LIO_PREDICTION')
                 and isinstance(payload.get('has_pose'), bool))
        if not valid:
            if self.icp_last_observation is not None:
                previous_time, previous_state = self.icp_last_observation
                self.icp_state_wall_s[previous_state] = (
                    self.icp_state_wall_s.get(previous_state, 0.)
                    + min(2., max(0., time.monotonic()-previous_time)))
            self.icp_status = self.icp_last_observation = None
            self.icp_previous_correction_age = None
            self.received.pop('icp_status', None)
            self.issued.pop('icp_status', None)
            entry['schema_error'] = 'ICP診断には既知のstateとboolのhas_poseが必要'
            self.event('icp_status', entry, key=('INVALID', None, False))
            return
        self.mark('icp_status')
        self.icp_status = payload
        now = time.monotonic()
        state = payload['state']
        self.icp_state_counts[state] = self.icp_state_counts.get(state, 0)+1
        if self.icp_last_observation is not None:
            previous_time, previous_state = self.icp_last_observation
            duration = min(2., max(0., now-previous_time))
            self.icp_state_wall_s[previous_state] = (
                self.icp_state_wall_s.get(previous_state, 0.)+duration)
        self.icp_last_observation = (now, state)
        age = payload.get('map_correction_age_s')
        finite_age = (isinstance(age, (int, float)) and not isinstance(age, bool)
                      and math.isfinite(age) and age >= 0)
        if finite_age:
            self.icp_max_correction_age_s = max(self.icp_max_correction_age_s or 0., age)
        if payload['has_pose'] and finite_age:
            if (self.icp_previous_correction_age is None
                    or age < self.icp_previous_correction_age):
                self.icp_observed_correction_updates += 1
            self.icp_previous_correction_age = age
        else:
            self.icp_previous_correction_age = None
        self.event('icp_status', entry, key=(state, payload.get('reason'), payload['has_pose']))

    def icp_summary(self) -> dict:
        durations = dict(self.icp_state_wall_s)
        if self.icp_last_observation is not None:
            previous_time, previous_state = self.icp_last_observation
            durations[previous_state] = durations.get(previous_state, 0.)+min(
                2., max(0., time.monotonic()-previous_time))
        total = sum(durations.values())
        return dict(state_message_counts=dict(self.icp_state_counts),
            state_observed_wall_s=durations,
            state_observed_wall_fraction={state: duration/total for state, duration
                                          in durations.items()} if total else {},
            max_map_correction_age_s=self.icp_max_correction_age_s,
            observed_correction_updates=self.icp_observed_correction_updates,
            last_status=self.icp_status,
            observation_method=('診断受信間の状態保持は最大2壁時計秒。時間割合はその観測範囲内。'
                '更新数は各has_pose観測区間の初回と補正age減少の観測数で、ICPの全採用回数ではない'))

    def icp_initialized(self) -> bool:
        """初期照合後はLIO予測を許容し、診断状態だけで停止を要求しない."""
        status = self.icp_status
        return bool(self.fresh('icp_status') and status and status.get('has_pose')
            and status.get('state') in ('ICP_TRACKING', 'LIO_PREDICTION')
            and (self.initial_pose_sent_ros_s is None
                 or self.issued.get('localization', -math.inf) > self.initial_pose_sent_ros_s))

    def on_fusion_status(self, message: FusionState) -> None:
        """位置出力が停止する初期化待ちも、型付き状態から直接記録する."""
        self.mark('fusion_status', message)
        self.event('fusion_status', dict(topic='/fusion/status',
            sim_s=self.diagnostic_sim_time(), payload=message_to_ordereddict(message)))

    def input_health(self) -> dict:
        """経路はラッチ、接触は無接触時に無送信もあるため別に監視する."""
        required = ['pose', 'scan', 'cmd', 'odom', 'hint', 'follower', 'navigation']
        sensors = ['points']
        if self.session_mode:
            required += ['localization']
            if self.localization_mode == 'icp':
                required += ['icp_status']
                sensors += ['lio_raw', 'imu']
            else:
                sensors += ['lio', 'lio_raw', 'imu', 'rtk']
        now = time.monotonic()
        return dict(required=required,
            stale=[name for name in required if not self.fresh(name)],
            monitored_sensors=sensors,
            sensor_stale=[name for name in sensors if not self.fresh(name)],
            received_counts=dict(self.received_counts),
            age_wall_s={key: now-value for key, value in self.received.items()},
            route_present=bool(self.route and self.route.waypoints),
            contact_publisher_count=self.count_publishers('/body_contacts'),
            contact_messages=self.contact_messages,
            contact_last_received_wall_s=(now-self.received['contacts']
                                         if 'contacts' in self.received else None))

    def ready_to_start(self) -> bool:
        health = self.input_health()
        return bool(not health['stale'] and not health['sensor_stale'] and health['route_present']
            and health['contact_publisher_count'] and self.follower
            and self.follower.state == 'IDLE'
            and self.follower.route_version == self.route.version
            and not self.follower.target_valid
            and self.navigation.state in ('waiting_input', 'target_reached')
            and self.navigation.reason != 'manual_resume_required'
            and (self.localization_mode != 'icp' or self.icp_initialized())
            and self.stopped())

    def planned_stop_ready(self) -> bool:
        """同世代の一時停止だけを、入力正常かつ停止継続後に解除可能とする."""
        if not (self.route and self.follower and self.navigation
                and self.follower.state == 'WAITING_STOP'
                and self.follower.route_version == self.route.version
                and not self.follower.target_valid
                and self.navigation.state in ('waiting_input', 'target_reached')
                and self.navigation.reason != 'manual_resume_required'
                and not self.input_health()['stale'] and self.stopped()):
            return False
        index = self.follower.active_waypoint_index
        if not 0 <= index < len(self.route.waypoints):
            return False
        waypoint = self.route.waypoints[index]
        return bool(waypoint.line_stop and not waypoint.signal_stop)

    def terminal_matches_route(self) -> bool:
        return bool(self.route and self.route.waypoints and self.follower
            and self.follower.state == 'FINISHED'
            and self.follower.route_version == self.route.version
            and self.follower.active_waypoint_index == len(self.route.waypoints)-1
            and self.follower.active_waypoint_label == self.route.waypoints[-1].label
            and self.fresh('follower'))

    def stopped(self) -> bool:
        tail = [r for r in self.stop_samples if r[0] >= time.monotonic()-self.started-2]
        return bool(len(tail) >= 5 and tail[-1][0]-tail[0][0] >= 1.7
            and self.fresh('pose') and self.fresh('cmd') and self.fresh('odom')
            and all(row[1] for row in tail))

    def on_scan(self, message: LaserScan) -> None:
        """URG の実受信スキャンを保持し、回避判定時の観測を保存可能にする."""
        self.count('scan', message)
        self.scan_metadata = dict(frame_id=message.header.frame_id,
            samples=len(message.ranges), angle_min=message.angle_min,
            angle_max=message.angle_max, angle_increment=message.angle_increment,
            range_min=message.range_min, range_max=message.range_max)
        self.latest_scan = dict(**self.scan_metadata,
            sim_s=message.header.stamp.sec+message.header.stamp.nanosec*1e-9,
            ranges=[float(r) if math.isfinite(r) else None for r in message.ranges])

    def on_hint(self, message: ObstacleAvoidanceHint) -> None:
        """回避器の出力と、直近に受信したスキャンを対応付けて記録する."""
        self.hint_count += 1
        self.mark('hint', message)
        if message.front_blocked:
            self.blocked_hint_count += 1
            if self.blocked_scan is None and self.latest_scan is not None:
                self.blocked_scan = dict(scan=self.latest_scan,
                    front_clearance_m=float(message.front_clearance_m),
                    hint_sim_s=message.header.stamp.sec+message.header.stamp.nanosec*1e-9,
                    note='判定受信時の直近スキャン。同一 stamp の厳密同期ではない')

    def on_lio(self, message: Odometry) -> None:
        self.mark('lio', message)
        p=message.pose.pose.position
        q=message.pose.pose.orientation
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        self.lio_samples.append([stamp,p.x,p.y,p.z,q.x,q.y,q.z,q.w])

    def on_raw_lio(self, message: Odometry) -> None:
        self.mark('lio_raw', message)
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.raw_lio_samples.append([
            self.stamp_seconds(message.header.stamp), p.x,p.y,p.z,q.x,q.y,q.z,q.w])

    def on_imu(self, message: Imu) -> None:
        self.mark('imu', message)
        self.imu_count += 1
        if self.imu_first is None:
            a=message.linear_acceleration
            self.imu_first=[a.x,a.y,a.z]

    def on_rtk(self, message: RtkStatus) -> None:
        self.mark('rtk', message)
        key=str(message.rtk_state)
        self.rtk_states[key]=self.rtk_states.get(key,0)+1

    def on_localization(self, message: PoseWithCovarianceStamped) -> None:
        self.mark('localization', message)
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.event('localization', dict(stamp=self.stamp_seconds(message.header.stamp),
            frame_id=message.header.frame_id, x=p.x, y=p.y, z=p.z,
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
        if self.gnss:
            self.gnss_count += 1
            if self.pose:
                self.localization_errors.append(math.hypot(p.x-self.pose[0], p.y-self.pose[1]))

    def count(self, key: str, message=None) -> None:
        self.counts[key] += 1
        self.mark(key, message)

    def on_contacts(self, message: Contacts) -> None:
        self.mark('contacts', message)
        self.contact_messages += 1
        self.contact_events += len(message.contacts)
        if message.contacts:
            self.event('contact', dict(contact_samples=len(message.contacts),
                                      payload=message_to_ordereddict(message)))

    def on_cmd(self, message: Twist) -> None:
        self.count('cmd')
        self.command = (message.linear.x, message.angular.z)

    def on_odom(self, message: Odometry) -> None:
        self.count('odom', message)
        self.speed = message.twist.twist.linear.x
        self.odom_lateral = message.twist.twist.linear.y
        self.odom_angular = message.twist.twist.angular.z
        self.max_speed = max(self.max_speed, abs(self.speed))

    def on_state(self, message: FollowerState) -> None:
        self.mark('follower', message)
        self.follower = message
        self.progress[message.route_version] = max(
            self.progress.get(message.route_version, -1), message.active_waypoint_index)
        self.event('follower', dict(stamp=self.stamp_seconds(message.header.stamp),
            state=message.state, version=message.route_version,
            index=message.active_waypoint_index, label=message.active_waypoint_label,
            target_valid=message.target_valid,
            target_distance_m=message.active_target_distance_m,
            front_blocked=message.front_blocked,
            left_offset_m=message.left_offset_m, right_offset_m=message.right_offset_m,
            avoidance_attempt_count=message.avoidance_attempt_count,
            reason=message.last_stagnation_reason,
            manual_start_stamp=self.stamp_seconds(message.manual_start_stamp)),
            key=(message.state, message.route_version, message.active_waypoint_index,
                 message.last_stagnation_reason))
        if not self.states or self.states[-1][1] != message.state:
            self.states.append((time.monotonic()-self.started, message.state))
        if self.terminal_matches_route() and self.finished is None:
            self.finished = time.monotonic()
            self.finished_sim = self.samples[-1][1] if self.samples else None
        elif not self.terminal_matches_route():
            self.finished = self.finished_sim = None

    def on_pose(self, message: TFMessage) -> None:
        for transform in message.transforms:
            if transform.child_frame_id not in ['icart_mini', 'terrain3d_world::icart_mini']:
                continue
            self.count('pose', transform)
            stamp = transform.header.stamp
            seconds = stamp.sec + stamp.nanosec*1e-9
            pose = PoseWithCovarianceStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = 'map'
            p = transform.transform.translation
            q = transform.transform.rotation
            pose.pose.pose.position.x, pose.pose.pose.position.y = p.x, p.y
            pose.pose.pose.position.z = p.z
            pose.pose.pose.orientation = q
            if not self.gnss and (self.dropout <= 0 or time.monotonic()-self.started < self.dropout):
                self.publisher.publish(pose)
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.pose = (p.x,p.y,p.z,yaw)
            elapsed = time.monotonic()-self.started
            if elapsed-self.last_write >= .1:
                row = (elapsed,seconds,*self.pose,*self.command,self.speed)
                self.writer.writerow(row)
                self.samples.append(row)
                self.stop_samples.append((elapsed,
                    self.fresh('cmd') and self.fresh('odom')
                    and abs(self.command[0]) < .01 and abs(self.command[1]) < .01
                    and math.hypot(self.speed, self.odom_lateral) < .02
                    and abs(self.odom_angular) < .02))
                self.last_write = elapsed

    def result(self) -> dict:
        """ラベル到達だけを合格とせず、真値距離と停止も評価する."""
        goal = self.trial['goal']
        error = math.hypot(self.pose[0]-goal[0],self.pose[1]-goal[1]) if self.pose else None
        tail = [r for r in self.samples if r[0] >= time.monotonic()-self.started-2]
        stopped = self.stopped()
        drift = math.hypot(tail[-1][2]-tail[0][2],tail[-1][3]-tail[0][3]) if tail else None
        health = self.input_health()
        endpoint = self.route.waypoints[-1] if self.route and self.route.waypoints else None
        route_goal_error = (math.hypot(self.pose[0]-endpoint.pose.position.x,
                                      self.pose[1]-endpoint.pose.position.y)
                            if endpoint and self.pose else None)
        after_dropout = [r for r in self.samples if self.dropout > 0 and r[0] > self.dropout+2]
        dropout_motion = sum(math.hypot(b[2]-a[2],b[3]-a[3])
                             for a,b in zip(after_dropout,after_dropout[1:]))
        dropout_pass = (self.dropout > 0 and len(after_dropout) >= 20
                        and after_dropout[-1][0]-after_dropout[0][0] >= 2
                        and any(abs(r[8]) > .1 for r in self.samples if r[0] < self.dropout)
                        and dropout_motion < .05 and stopped
                        and all(abs(r[6]) < .01 and abs(r[7]) < .01 for r in after_dropout))
        return dict(dropout_stop_pass=dropout_pass,
                    localization_mode=self.localization_mode,
                    gnss_pose_messages=self.gnss_count if self.localization_mode != 'icp' else 0,
                    localization_pose_messages=self.received_counts.get('localization', 0),
                    icp_diagnostics=self.icp_summary() if self.localization_mode == 'icp' else None,
                    localization_xy_rmse_m=(math.sqrt(sum(e*e for e in self.localization_errors)
                        /len(self.localization_errors)) if self.localization_errors else None),
                    counts=self.counts, states=self.states, final_pose=self.pose,
                    goal_error_m=error, max_odom_speed_mps=self.max_speed,
                    stopped_last_2s=stopped, drift_last_2s_m=drift,
                    body_contact_events=self.contact_events,
                    body_contact_messages=self.contact_messages,
                    input_health=health, input_faults=self.input_faults,
                    transitions=self.transitions, progress_max_index=self.progress,
                    current_route_version=self.route.version if self.route else None,
                    current_route_waypoints=len(self.route.waypoints) if self.route else 0,
                    current_route_end=(dict(label=endpoint.label,
                        x=endpoint.pose.position.x, y=endpoint.pose.position.y) if endpoint else None),
                    current_follower=(dict(state=self.follower.state,
                        version=self.follower.route_version,
                        index=self.follower.active_waypoint_index,
                        label=self.follower.active_waypoint_label) if self.follower else None),
                    terminal_matches_route=self.terminal_matches_route(),
                    route_goal_error_m=route_goal_error,
                    manual_start_sent_wall_s=self.manual_start_sent,
                    goal_pass=bool(self.terminal_matches_route()
                                   and error is not None and error<.7 and stopped
                                   and route_goal_error is not None and route_goal_error<.7
                                   and drift is not None and drift<.05
                                   and not health['stale'] and health['contact_publisher_count'] > 0
                                   and all(self.counts.values()) and self.contact_events == 0),
                    dropout_wall_s=self.dropout, elapsed_wall_s=time.monotonic()-self.started,
                    motion_after_dropout_grace_m=dropout_motion if self.dropout > 0 else None,
                    nonzero_cmd_after_dropout_grace=sum(abs(r[6])>.01 or abs(r[7])>.01
                                                       for r in after_dropout),
                    limitations=[
                                 ('共通bringupの固定地図ICP/LIOによる閉ループ評価。初期化条件はplanに記録。'
                                  'センサ誤差・車体特性は未校正の仮定' if self.localization_mode == 'icp' else
                                  '共通bringupの模擬GNSS/LIO融合による閉ループ評価。センサ誤差・車体特性は未校正の仮定')
                                 if self.session_mode else
                                 ('模擬GNSSを含む独立terrain構成。LIO・融合の有無は起動条件とlocalization_modeに示す。誤差モデルは未校正'
                                  if self.gnss else
                                  '真値由来の自己位置による走行評価。GNSS/LIOの推定精度は評価対象外'),
                                 '接触監視は車体・支柱・GNSSアンテナ。車輪とキャスタは対象外',
                                 '接触bridgeの存在は監視動作の証明ではない。別の陽性確認が必要',
                                 'localization_xy_rmse_mは受信時の直近真値との非同期参考値。測位stampと座標はtelemetryへ記録',
                                 '停止継続は壁時計2秒。シミュレーション時間は軌跡へ別記録'])


def dds_execution_conditions() -> dict:
    """DDS設定を変更せず、実効RMWと明示プロファイルの内容を監査用に記録する."""
    configured_profile = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE')
    profile = dict(environment_value=configured_profile, status='unset',
                   resolved_path=None, sha256=None)
    if configured_profile:
        try:
            path = Path(configured_profile).resolve(strict=True)
            if not path.is_file():
                raise ValueError('通常ファイルではありません')
            with path.open('rb') as stream:
                digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        except (OSError, ValueError) as exc:
            raise ValueError('FASTRTPS_DEFAULT_PROFILES_FILEを監査できません: '
                             +str(exc)) from exc
        profile.update(status='readable', resolved_path=str(path), sha256=digest)
    return dict(rmw_implementation=rclpy.get_rmw_implementation_identifier(),
                rmw_implementation_environment=os.environ.get('RMW_IMPLEMENTATION'),
                fastrtps_default_profiles_file=profile)


def prepare_session_evaluation(args: argparse.Namespace) -> tuple[dict, dict, dict]:
    """共通起動の入力と出力を検査する。ROS初期化やノード起動は行わない."""
    from geo_pose_converter.geo_core import load_projection_config_from_yaml
    from icart_bringup.localization_config import localization_settings
    from icart_bringup.session_core import load_session, validate_domain
    session = args.session.resolve()
    data = load_session(session, 'simulation')
    localization_mode, _ = localization_settings(data)
    initial_pose = getattr(args, 'initial_pose', None)
    if initial_pose is not None:
        if localization_mode != 'icp':
            raise ValueError('--initial-poseはlocalization_mode=icpのsession専用')
        if len(initial_pose) != 6 or any(not math.isfinite(value) for value in initial_pose):
            raise ValueError('--initial-poseには有限のX Y Z ROLL_DEG PITCH_DEG YAW_DEGが必要')
    initialization = dict(source=('explicit_initial_pose_once' if initial_pose is not None
                                  else 'gnss_seed' if localization_mode == 'icp'
                                  else 'session_gnss_lio'),
                          explicit_pose_xyz_rpy_deg=initial_pose,
                          continuous_truth_pose_input=False)
    if initial_pose is not None:
        initialization['frame_id'] = load_projection_config_from_yaml(
            data['projection_params']).map_frame_id
    domain = (args.domain_id if args.domain_id is not None
              else int(data.get('simulation_domain_id', 86)))
    validate_domain(data, 'simulation', domain)
    trial = json.loads((Path(data['trial_directory'])/'trial.json').read_text())
    if not trial.get('points') or len(trial.get('goal', [])) < 2:
        raise ValueError('trial.jsonにはpointsとgoalが必要')
    output = args.output.resolve()
    if any((output/name).exists() for name in ['result.json', 'trajectory.csv', 'telemetry.jsonl']):
        raise ValueError('評価結果を上書きしない。新しい--outputを指定してください')
    command = ['ros2', 'launch', 'icart_bringup', 'bringup.launch.py',
        'session:='+str(session), 'environment:=simulation', 'localization_mode:='+localization_mode,
        'start_ui:=false', 'start_teleop:=false', 'record_bag:=false',
        'initial_drive_mode:=autonomous', 'use_ai_advice:=false',
        'fusion_log:='+str(output/'fusion.jsonl')]
    plan = dict(mode='session', session=str(session), output=str(output), domain_id=domain,
        command=command, trial_directory=data['trial_directory'], localization_mode=localization_mode,
        localization_initialization=initialization,
        dds=dds_execution_conditions(),
        clock='simulation', use_ai_advice=False, startup_timeout_wall_s=args.startup_timeout,
        timeout_wall_s=args.timeout, stagnation_timeout_wall_s=args.stagnation_timeout,
        start_policy='fresh inputs and IDLE; one manual_start only; no automatic recovery',
        stop_policy=('acknowledge line_stop after fresh stationary input; signal stops require intervention'
                     if args.ack_planned_stops else 'WAITING_STOP requires intervention'),
        ack_planned_stops=args.ack_planned_stops)
    output.mkdir(parents=True, exist_ok=True)
    (output/'evaluation_plan.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2))
    (output/'trial.json').write_text(json.dumps(trial, ensure_ascii=False, indent=2))
    return data, trial, plan


def publish_initial_pose_once(monitor: Monitor, publisher, values: list[float],
                              frame_id: str) -> bool:
    """ICP受信準備後、明示された地図座標の初期姿勢だけを1回送信する."""
    if (monitor.initial_pose_sent_ros_s is not None or publisher.get_subscription_count() == 0
            or not all(monitor.fresh(key) for key in ('points', 'lio_raw', 'imu', 'icp_status'))):
        return False
    message = PoseWithCovarianceStamped()
    message.header.stamp = monitor.get_clock().now().to_msg()
    message.header.frame_id = frame_id
    p, q = message.pose.pose.position, message.pose.pose.orientation
    p.x, p.y, p.z = map(float, values[:3])
    roll, pitch, yaw = [math.radians(value)*.5 for value in values[3:]]
    sr, cr, sp, cp, sy, cy = (math.sin(roll), math.cos(roll), math.sin(pitch),
                             math.cos(pitch), math.sin(yaw), math.cos(yaw))
    q.x, q.y, q.z, q.w = (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                           cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)
    publisher.publish(message)
    monitor.initial_pose_sent_ros_s = monitor.stamp_seconds(message.header.stamp)
    monitor.icp_status = None
    monitor.event('initial_pose', dict(count=1, source='explicit_cli',
        stamp=monitor.initial_pose_sent_ros_s, frame_id=frame_id, xyz_rpy_deg=list(values)))
    return True


def stop_process(process: subprocess.Popen) -> None:
    """起動した共通launchのgroupを段階的に停止し、終了した親も回収する."""
    for sig, timeout in [(signal.SIGINT, 8.), (signal.SIGTERM, 3.), (signal.SIGKILL, 3.)]:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                break
            time.sleep(.05)
        else:
            continue
        break
    process.wait(timeout=3.)


def evaluate_session(args: argparse.Namespace) -> int:
    """sessionの自己位置推定を計測し、異常復旧の開始操作を代行しない."""
    data, trial, plan = prepare_session_evaluation(args)
    if args.prepare_only:
        print(json.dumps(plan, ensure_ascii=False, indent=2), flush=True)
        return 0
    output = args.output.resolve()
    os.environ['ROS_DOMAIN_ID'] = str(plan['domain_id'])
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    environment = dict(os.environ, ROS_LOG_DIR=str(output/'ros'))
    rclpy.init()
    localization_mode = plan.get('localization_mode', 'gnss')
    monitor = Monitor(trial, output, 0., session_mode=True, localization_mode=localization_mode)
    start_pub = monitor.create_publisher(Bool, '/manual_start', 10)
    initial_pose = getattr(args, 'initial_pose', None)
    initial_pose_pub = (monitor.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
                        if initial_pose is not None else None)
    process = None
    result = dict(plan=plan, localization_mode=localization_mode,
                  termination_reason='exception', manual_start_count=0, initial_pose_count=0,
                  manual_start_acknowledged=False, process_failures=[],
                  human_recovery_count=0, planned_stop_acknowledgements=0,
                  prestart_max_abs_cmd=0.)
    try:
        with (output/'bringup.log').open('w') as stream:
            process = subprocess.Popen(plan['command'], env=environment, stdout=stream,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        deadline = monitor.started+args.timeout
        startup_deadline = monitor.started+args.startup_timeout
        last_progress = monitor.started
        progress_anchor = None
        progress_index = None
        previous_ack = 0.
        acknowledged_stops = set()
        next_report = monitor.started
        while time.monotonic() < deadline:
            rclpy.spin_once(monitor, timeout_sec=.05)
            now = time.monotonic()
            if process.poll() is not None:
                result['process_failures'].append(['bringup', process.returncode])
                result['termination_reason'] = 'process_exit'
                break
            if monitor.contact_events:
                result['termination_reason'] = 'body_contact'
                break
            state = monitor.follower
            navigation = monitor.navigation
            if state and state.state == 'ERROR':
                result['termination_reason'] = 'follower_error'
                break
            if result['manual_start_count'] == 0:
                result['prestart_max_abs_cmd'] = max(
                    result['prestart_max_abs_cmd'], *map(abs, monitor.command))
                if result['prestart_max_abs_cmd'] > .01:
                    result['termination_reason'] = 'command_before_start'
                    break
                if initial_pose_pub is not None and publish_initial_pose_once(
                        monitor, initial_pose_pub, initial_pose,
                        plan['localization_initialization']['frame_id']):
                    result['initial_pose_count'] = 1
                    result['initial_pose_sent_ros_s'] = monitor.initial_pose_sent_ros_s
                initialization_sent = initial_pose_pub is None or result['initial_pose_count'] == 1
                if (initialization_sent and monitor.ready_to_start()
                        and start_pub.get_subscription_count() > 0):
                    previous_ack = monitor.stamp_seconds(state.manual_start_stamp)
                    monitor.manual_start_sent = now-monitor.started
                    start_pub.publish(Bool(data=True))
                    result['manual_start_count'] = 1
                    result['manual_start_sent_ros_s'] = monitor.get_clock().now().nanoseconds*1e-9
                    monitor.event('manual_start', dict(count=1))
                    last_progress = now
                    progress_anchor = monitor.pose
                    progress_index = (state.route_version, state.active_waypoint_index)
                elif now >= startup_deadline:
                    result['termination_reason'] = 'startup_timeout'
                    break
            else:
                if state and monitor.stamp_seconds(state.manual_start_stamp) > previous_ack:
                    result['manual_start_acknowledged'] = True
                health = monitor.input_health()
                sensor_key = tuple(health['sensor_stale'])
                if monitor.transition_keys.get('sensor_health') != sensor_key:
                    monitor.event('sensor_health', dict(stale=health['sensor_stale']),
                                  key=sensor_key)
                if health['stale']:
                    monitor.input_faults.append(dict(wall_s=now-monitor.started,
                                                     stale=health['stale']))
                    result['termination_reason'] = 'input_timeout'
                    break
                if navigation and (navigation.state == 'input_stale'
                                   or navigation.reason == 'manual_resume_required'):
                    result['termination_reason'] = 'navigation_requires_recovery'
                    break
                if state and state.state == 'WAITING_STOP':
                    stop_key = (state.route_version, state.active_waypoint_index)
                    if not args.ack_planned_stops:
                        result['termination_reason'] = 'planned_stop_requires_ack'
                        break
                    if monitor.planned_stop_ready() and stop_key not in acknowledged_stops:
                        start_pub.publish(Bool(data=True))
                        acknowledged_stops.add(stop_key)
                        result['planned_stop_acknowledgements'] += 1
                        monitor.event('planned_stop_ack', dict(version=stop_key[0],
                            index=stop_key[1], label=state.active_waypoint_label,
                            stopped_last_2s=True, truth=monitor.pose))
                elif (state and state.state == 'IDLE'
                      and now-monitor.started-monitor.manual_start_sent > 5.):
                    result['termination_reason'] = 'start_not_accepted'
                    break
                current_index = ((state.route_version, state.active_waypoint_index)
                                 if state else None)
                moved = (monitor.pose is not None and progress_anchor is not None
                         and math.hypot(monitor.pose[0]-progress_anchor[0],
                                        monitor.pose[1]-progress_anchor[1]) >= .1)
                advanced = bool(current_index and progress_index
                    and current_index[0] == progress_index[0]
                    and current_index[1] > progress_index[1])
                if moved or advanced:
                    last_progress, progress_anchor = now, monitor.pose
                progress_index = current_index
                if now-last_progress >= args.stagnation_timeout:
                    result['termination_reason'] = 'progress_timeout'
                    break
                if monitor.finished and now-monitor.finished >= 4.:
                    result['termination_reason'] = 'finished'
                    break
            if now >= next_report:
                print(json.dumps(dict(wall_s=round(now-monitor.started, 1),
                    state=state.state if state else None,
                    index=state.active_waypoint_index if state else None,
                    route_version=state.route_version if state else None,
                    truth=monitor.pose, stale=monitor.input_health()['stale']),
                    ensure_ascii=False), flush=True)
                next_report = now+10.
        else:
            result['termination_reason'] = 'wall_timeout'
        result['no_progress_wall_s'] = time.monotonic()-last_progress
    except (Exception, KeyboardInterrupt) as exc:
        result['exception'] = f'{type(exc).__name__}: {exc}'
        result['termination_reason'] = 'interrupted' if isinstance(exc, KeyboardInterrupt) else 'exception'
    finally:
        previous_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            try:
                # 判定は終了操作前に固定し、停止後に届いたゼロ速度で合格にしない。
                result.update(monitor.result())
                result['localization_mode'] = localization_mode
                result['no_human_intervention_pass'] = bool(result.get('goal_pass')
                    and result['manual_start_count'] == 1 and result['manual_start_acknowledged']
                    and result['termination_reason'] == 'finished' and not result['process_failures'])
                result['goal_pass'] = result['no_human_intervention_pass']
                result['rtk_state_counts'] = monitor.rtk_states
                result['lio_messages'] = len(monitor.lio_samples)
                result['raw_lio_messages'] = len(monitor.raw_lio_samples)
                result['imu_messages'] = monitor.imu_count
                result['urg_scan'] = monitor.scan_metadata
                result['obstacle_hint_messages'] = monitor.hint_count
                result['front_blocked_hint_messages'] = monitor.blocked_hint_count
                result['elapsed_sim_s'] = (monitor.samples[-1][1]-monitor.samples[0][1]
                                           if len(monitor.samples) > 1 else 0.)
                result['realtime_factor'] = result['elapsed_sim_s']/max(result['elapsed_wall_s'], .001)
            except (Exception, KeyboardInterrupt) as exc:
                result['scoring_error'] = f'{type(exc).__name__}: {exc}'
                result['goal_pass'] = result['no_human_intervention_pass'] = False
        finally:
            try:
                try:
                    if process is not None:
                        stop_process(process)
                    result['processes_reaped'] = process is None or process.poll() is not None
                except Exception as exc:
                    result['shutdown_error'] = f'{type(exc).__name__}: {exc}'
                    result['processes_reaped'] = False
                    result['goal_pass'] = result['no_human_intervention_pass'] = False
            finally:
                signal.signal(signal.SIGINT, previous_sigint)
        for name, samples in [('lio_trajectory.csv', monitor.lio_samples),
                              ('raw_lio_trajectory.csv', monitor.raw_lio_samples)]:
            with (output/name).open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(['sim_s','x','y','z','qx','qy','qz','qw'])
                writer.writerows(samples)
        if monitor.blocked_scan is not None:
            (output/'urg_blocked_scan.json').write_text(
                json.dumps(monitor.blocked_scan, ensure_ascii=False, indent=2))
        monitor.stream.close()
        monitor.telemetry.close()
        monitor.destroy_node()
        rclpy.try_shutdown()
        (output/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    return 0 if result['goal_pass'] else 1


def evaluate(args: argparse.Namespace) -> int:
    """全プロセスを専用 group で起動し、失敗時も終了処理する."""
    output = args.world.resolve()
    trial = json.loads((output/'trial.json').read_text())
    config = output/'route_config.yaml'
    config.write_text(yaml.safe_dump(dict(blocks=[dict(type='fixed', name='terrain',
                                                      segment_id='route.csv')])))
    # 生成器のprojection.yamlとそのprovenance hashを保持する。
    projection_file = output/'evaluation_projection.yaml'
    projection_file.write_text(yaml.safe_dump({'/**': {'ros__parameters':
        dict(trial.get('projection', {}), projection_id='terrain_trial')}}))
    # 実機側の既定 DDS domain と Gazebo partition から隔離する。
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id if args.domain_id is not None else 86)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['GZ_PARTITION'] = 'terrain_trial_'+str(os.getpid())
    environment = dict(os.environ)
    environment['GZ_SIM_RESOURCE_PATH'] = str(output)+':'+environment.get('GZ_SIM_RESOURCE_PATH','')
    environment['ROS_LOG_DIR'] = str(output/'ros')
    processes = []
    streams = []

    def start(name: str, command: list[str]) -> None:
        stream = (output/(name+'.log')).open('w')
        streams.append(stream)
        processes.append((name, subprocess.Popen(command, env=environment, stdout=stream,
                                                 stderr=subprocess.STDOUT, start_new_session=True)))

    def node(package: str, executable: str, params: dict, remaps: dict = None) -> None:
        parameter_file = output/(executable+'.yaml')
        parameter_file.write_text(yaml.safe_dump({'/**': {'ros__parameters':params}}))
        command = ['ros2','run',package,executable,'--ros-args','--params-file',str(parameter_file)]
        for source, destination in (remaps or {}).items():
            command += ['-r',source+':='+destination]
        start(executable,command)

    rclpy.init()
    monitor = Monitor(trial,output,args.dropout,args.gnss)
    result = {}
    try:
        start('gazebo',['gz','sim','-s','-r','--physics-engine',args.physics_engine,
                        str(output/'trial.sdf')])
        if args.bridge:
            bridge = args.bridge
        else:
            from ament_index_python.packages import get_package_prefix
            bridge = str(Path(get_package_prefix('ros_gz_bridge'))
                         / 'lib/ros_gz_bridge/parameter_bridge')
        start('bridge',[bridge,
            '/model/icart_mini/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/ypspur_ros/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/body_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/mid360/livox/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            *(['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               '/sim/mid360/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'] if args.fastlio else []),
            '--ros-args','-r','/model/icart_mini/pose:=/truth'])
        if args.fastlio:
            shutil.copyfile(args.fastlio_config, output/'fastlio_params.yaml')
            if args.record_lio_map:
                start('lio_map_recorder', ['python3',
                    str(Path(__file__).parent/'lio_map_recorder_node.py'),
                    '--output', str(output/'lio_map_scans')])
            start('lio_adapter', ['python3', str(Path(__file__).parent/'lio_sensor_adapter_node.py'),
                '--ros-args', '-p', 'noise_profile:='+args.lio_noise_profile,
                '-p', 'noise_seed:='+str(args.lio_noise_seed),
                '-p', 'noise_log:='+str(output/'sensor_noise.json')])
            start('fastlio', [str(args.fastlio.resolve()), '--ros-args',
                '--params-file',str(output/'fastlio_params.yaml'),
                '-r','/Odometry:=/lio/odometry'])
            # 落下・姿勢整定と静止 IMU 初期化を待ち、走行開始前から記録する。
            warmup = time.monotonic()+8.
            warmup_deadline=warmup+30.
            while time.monotonic()<warmup or len(monitor.lio_samples)<10:
                rclpy.spin_once(monitor,timeout_sec=.05)
                if time.monotonic()>warmup_deadline:
                    raise RuntimeError('FAST-LIO の静止初期化が期限内に完了しない')
        if args.gnss:
            origin = trial.get('projection', dict(origin_latitude=36.082628231,
                origin_longitude=140.076144739, origin_altitude=67.078))
            node('obstacle_route_sim', 'gnss_simulator_node.py',
                 dict(**origin, dropout_sec=float(args.dropout), start_wall_sec=monitor.started,
                      horizontal_sigma_m=args.gnss_sigma,
                      buildings_json=str(output/"world.json") if args.building_gnss else "",
                      float_enter_m=args.float_enter, float_exit_m=args.float_enter+3.,
                      heading_reference='antenna_baseline' if args.fusion else 'vehicle_forward',
                      baseline_sigma_m=.002 if args.fusion else 0.,
                      baseline_float_sigma_m=.04 if args.fusion else 0.,
                      baseline_shift_m=args.baseline_shift,
                      baseline_shift_after_s=args.baseline_shift_after,
                      heading_fault_deg=args.heading_fault, heading_fault_after_s=args.heading_fault_after,
                      heading_fault_duration_s=args.heading_fault_duration))
            node('geo_pose_converter', 'geo_pose_converter_node', origin,
                 {'gnss/pose_enu': '/gnss/pose_enu' if args.fusion else '/localization/pose_enu'})
            if args.fusion:
                node('gnss_lio_fusion', 'fusion_node',
                     dict(**origin, use_sim_time=True, gnss_heading_offset_deg=180.,
                          output_log=str(output/'fusion.jsonl')))
        if args.contact_probe:
            probe = monitor.create_publisher(Twist,'/cmd_vel',10)
            def probe_tick() -> None:
                command = Twist()
                command.linear.x = .3 if not monitor.contact_events else 0.0
                probe.publish(command)
            monitor.create_timer(.05,probe_tick)
        else:
            node('route_planner','route_planner',
                 dict(config_yaml_path=str(config),csv_base_dir=str(output),
                      projection_config_path=str(projection_file)))
            node('route_manager','route_manager',
                 dict(start_label='0',goal_label=str(len(trial['points'])-1),checkpoint_labels=['']))
            node('route_follower','route_follower',dict(start_immediately=True, use_ai_advice=False))
            node('obstacle_monitor','obstacle_monitor',{})
            node('robot_navigator','robot_navigator',dict(log_csv_path=str(output/'control.csv'), require_motion_limits=False),
                 dict(odom='/ypspur_ros/odom',cmd_vel='/cmd_vel/autonomous'))
            node('drive_mode_manager','drive_cmd_mux_node',dict(initial_mode='autonomous'),
                 {'cmd_vel/autonomous':'/cmd_vel/fusion_limited'} if args.fusion else None)
        deadline = time.monotonic()+args.timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(monitor,timeout_sec=.05)
            failures = [(name,p.returncode) for name,p in processes if p.poll() is not None]
            if failures:
                result['process_failures'] = failures
                break
            if monitor.finished and time.monotonic()-monitor.finished >= 4:
                break
            if args.contact_probe and monitor.contact_events > 0:
                break
        result.update(monitor.result())
        if args.fusion:
            result['localization_mode'] = 'gnss_lio_fusion'
        result["rtk_state_counts"] = monitor.rtk_states
        result['lio_messages'] = len(monitor.lio_samples)
        result['imu_messages'] = monitor.imu_count
        result['imu_first_acceleration'] = monitor.imu_first
        result['urg_scan'] = monitor.scan_metadata
        result['obstacle_hint_messages'] = monitor.hint_count
        result['front_blocked_hint_messages'] = monitor.blocked_hint_count
        if monitor.blocked_scan is not None:
            (output/'urg_blocked_scan.json').write_text(
                json.dumps(monitor.blocked_scan, ensure_ascii=False, indent=2))
        if args.fastlio:
            with (output/'lio_trajectory.csv').open('w') as stream:
                writer=csv.writer(stream)
                writer.writerow(['sim_s','x','y','z','qx','qy','qz','qw'])
                writer.writerows(monitor.lio_samples)
            truth_array=np.array([[r[1],r[2],r[3],r[5]] for r in monitor.samples])
            quality,_=evaluate_lio(truth_array,np.array(monitor.lio_samples))
            result['lio_quality']=quality
        result['contact_probe_pass'] = monitor.contact_events > 0 if args.contact_probe else None
    finally:
        # 終了指令を仮想 bridge に送ってから起動した group のみを終了する。
        stop = monitor.create_publisher(Twist,'/cmd_vel',10)
        stop.publish(Twist())
        for _, process in reversed(processes):
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for _, process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        result['processes_reaped'] = all(p.poll() is not None for _,p in processes)
        monitor.stream.close()
        monitor.telemetry.close()
        monitor.destroy_node()
        rclpy.shutdown()
        for stream in streams:
            stream.close()
        (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)
    return 0 if (not args.fastlio or result.get('lio_quality',{}).get('pass_lio',False)) and not result.get('process_failures') and (result.get('goal_pass')
        or result.get('contact_probe_pass') or result.get('dropout_stop_pass')) else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fastlio',type=Path,help='FAST-LIO 実行ファイル。指定時に IMU/clock を bridge')
    parser.add_argument('--lio-noise-profile', choices=['reference','field_assumed','conservative'],
                        default='field_assumed')
    parser.add_argument('--lio-noise-seed', type=int, default=1)
    parser.add_argument('--record-lio-map', action='store_true',
                        help='FAST-LIO 登録済み点群を 1 Hz で分割保存する')
    parser.add_argument('--fastlio-config', type=Path, default=default_fastlio_config())
    parser.add_argument('--physics-engine', default='gz-physics-dartsim-plugin')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--world', type=Path, help='独立した短距離terrain試験の生成物')
    source.add_argument('--session', type=Path, help='共通bringupで評価するsession.yaml')
    parser.add_argument('--output', type=Path, help='session評価の新規結果ディレクトリ')
    parser.add_argument('--prepare-only', action='store_true', help='session検査・実行計画の保存のみ')
    parser.add_argument('--initial-pose', type=float, nargs=6,
                        metavar=('X', 'Y', 'Z', 'ROLL_DEG', 'PITCH_DEG', 'YAW_DEG'),
                        help='ICP sessionの明示初期姿勢を受信準備後に1回だけ送信する')
    parser.add_argument('--ack-planned-stops', action='store_true',
                        help='sessionの一時停止点で停止確認後の再開操作を模擬する。信号・異常は解除しない')
    parser.add_argument('--startup-timeout', type=float, default=60.)
    parser.add_argument('--stagnation-timeout', type=float, default=90.,
                        help='開始後に真値0.1m移動またはWP進捗がない壁時計秒数')
    parser.add_argument('--timeout', type=float, default=90)
    parser.add_argument('--dropout', type=float, default=0)
    parser.add_argument('--gnss', action='store_true')
    parser.add_argument('--fusion', action='store_true', help='GNSS/LIO融合位置で閉ループ走行する')
    parser.add_argument('--heading-fault', type=float, default=0.)
    parser.add_argument('--heading-fault-after', type=float, default=20.)
    parser.add_argument('--heading-fault-duration', type=float, default=0.)
    parser.add_argument('--baseline-shift', type=float, default=0.)
    parser.add_argument('--baseline-shift-after', type=float, default=0.)
    parser.add_argument('--building-gnss',action='store_true')
    parser.add_argument('--float-enter',type=float,default=12.)
    parser.add_argument('--gnss-sigma', type=float, default=.02)
    parser.add_argument('--bridge')
    parser.add_argument('--domain-id', type=int, choices=range(1,233),
                        help='独立terrainは86、sessionは設定されたsimulation_domain_id')
    parser.add_argument('--contact-probe',action='store_true',
                        help='走行スタックを起動せず仮想障害物へ接近して接触監視を陽性確認する')
    arguments = parser.parse_args()
    if any(not math.isfinite(value) or value <= 0 for value in [
            arguments.timeout, arguments.startup_timeout, arguments.stagnation_timeout]):
        parser.error('timeoutは有限の正値が必要')
    if arguments.session:
        if not arguments.output:
            parser.error('--sessionには--outputが必要')
        if arguments.fastlio or arguments.fusion or arguments.gnss or arguments.contact_probe or arguments.dropout:
            parser.error('--sessionのセンサ構成はsessionで指定。独立terrain用引数との併用不可')
        raise SystemExit(evaluate_session(arguments))
    if (arguments.output or arguments.prepare_only or arguments.ack_planned_stops
            or arguments.initial_pose is not None):
        parser.error('--output/--prepare-only/--ack-planned-stops/--initial-poseは--sessionと併用する')
    if arguments.record_lio_map and not arguments.fastlio:
        parser.error('--record-lio-map には --fastlio が必要')
    if arguments.fusion and not (arguments.fastlio and arguments.gnss):
        parser.error('--fusion には --fastlio と --gnss が必要')
    raise SystemExit(evaluate(arguments))
