"""Optional read-only announcement node; never publishes a motion command."""
from dataclasses import replace
import fcntl
import json
import math
import os
from pathlib import Path
import queue
import tempfile
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tc_route_msgs.msg import DriveModeStatus, FollowerState, NavigationStatus, AvoidanceStatus, Route
from tc_diagnostics import DiagnosticReporter, ASPECT_DEVICE, OK, ERROR, report_alive

from .announcement_core import Announcement, AnnouncementEngine
from .audio_player import OpenJTalkBackend, SpeechPlayer


def ntp_state(path, now, boot):
    try:
        state = json.loads(Path(path).read_text())
        age = now - float(state['checked_monotonic'])
        if (state.get('boot_id') != boot or not math.isfinite(age) or not 0 <= age <= 3.
                or state.get('clock_source') != 'ntp' or state.get('clock_error')):
            return None
        result = state.get('clock_ready')
        return result if isinstance(result, bool) else None
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        return None


class VoiceNode(Node):
    def __init__(self):
        super().__init__('robot_voice')
        self.declare_parameter('announce_waypoints', False)
        self.declare_parameter('audio_device', 'default')
        self.declare_parameter('clock_status_path', '/run/icart-clock/status.json')
        self.declare_parameter('audio_enabled', True)
        # Prevent duplicate speakers even when multiple GUIs launch the optional profile.
        lock_root = Path(os.environ.get('XDG_RUNTIME_DIR', tempfile.gettempdir()))
        self._instance_lock = (lock_root/f'robot-voice-{os.getuid()}-{os.environ.get("ROS_DOMAIN_ID", "0")}.lock').open('a')
        try:
            fcntl.flock(self._instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._instance_lock.close()
            raise RuntimeError('音声案内ノードは既に起動しています') from None
        self.engine = AnnouncementEngine(self.get_parameter('announce_waypoints').value)
        self.backend = OpenJTalkBackend(device=self.get_parameter('audio_device').value)
        self.player = SpeechPlayer(self.backend, self._valid)
        self.audio_enabled = self.get_parameter('audio_enabled').value
        self._status_pub = self.create_publisher(String, '/robot_voice/status', 10)
        self._events_pub = self.create_publisher(String, '/robot_voice/events', 10)
        self._boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self._last_status = 0.
        self._last_clock = 0.
        self.diagnostics = DiagnosticReporter(self)
        report_alive(self.diagnostics)
        self.create_subscription(DriveModeStatus, '/drive_mode_status', self._drive, 10)
        self.create_subscription(FollowerState, '/follower_state', self._follower, 10)
        self.create_subscription(NavigationStatus, '/navigation_status', self._navigation, 10)
        self.create_subscription(AvoidanceStatus, '/avoidance_status', self._avoidance, 10)
        self.create_subscription(Odometry, '/ypspur_ros/odom', self._odom, 10)
        route_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Route, '/active_route', self._route, route_qos)
        self.create_subscription(String, '/robot_voice/command', self._command, 10)
        self.create_timer(.1, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _fresh(self, message, limit=2.):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        return math.isfinite(stamp) and -.1 <= now - stamp <= limit

    def _drive(self, msg):
        if self._fresh(msg):
            mode = {msg.MODE_AUTONOMOUS: 'autonomous', msg.MODE_MANUAL: 'manual'}.get(msg.mode)
            self.engine.update('drive', dict(mode=mode,
                source='autonomous' if msg.output_source == msg.SOURCE_AUTONOMOUS_CMD else 'other',
                linear=msg.output_linear_x, angular=msg.output_angular_z), time.monotonic())

    def _follower(self, msg):
        if self._fresh(msg):
            self.engine.update('follower', dict(state=msg.state, index=msg.active_waypoint_index,
                label=msg.active_waypoint_label, version=msg.route_version), time.monotonic())

    def _navigation(self, msg):
        if self._fresh(msg):
            self.engine.update('navigation', dict(state=msg.state, reason=msg.reason), time.monotonic())

    def _avoidance(self, msg):
        if self._fresh(msg, 3.):
            self.engine.update_avoidance(dict(source=msg.source, plan_id=msg.plan_id, phase=msg.phase,
                side=msg.side, distance=msg.lateral_distance_m), time.monotonic())

    def _odom(self, msg):
        if self._fresh(msg):
            self.engine.update('odom', dict(linear=msg.twist.twist.linear.x,
                angular=msg.twist.twist.angular.z), time.monotonic())

    def _route(self, msg):
        self.engine.update('route', dict(signal_indices=[i for i, wp in enumerate(msg.waypoints) if wp.signal_stop]), time.monotonic())

    def _command(self, message):
        if message.data in ('waypoints_on', 'waypoints_off'):
            self.engine.set_waypoints(message.data == 'waypoints_on')
        elif message.data == 'test':
            self._offer(Announcement('test', '音声テストです', time.monotonic()+10., ('test',)))
        self.player.maintain()

    def _valid(self, event, now, playing=False):
        return self.engine.valid(replace(event, expires=float('inf')) if playing else event, now)

    def _offer(self, event):
        record = dict(event=event.key, text=event.text, phase='queued', checked_unix=time.time())
        self._events_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
        if self.audio_enabled:
            self.player.submit(event)

    def _tick(self):
        now = time.monotonic()
        if now - self._last_clock >= 1.:
            self._last_clock = now
            if not self.get_parameter('use_sim_time').value:
                value = ntp_state(self.get_parameter('clock_status_path').value, now, self._boot)
                self.engine.update('clock', dict(ready=value), now)
        for event in self.engine.tick(now):
            self._offer(event)
        self.player.maintain()
        while True:
            try:
                record = self.player.audit.get_nowait()
            except queue.Empty:
                break
            record['checked_unix'] = time.time()
            self._events_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
        if now - self._last_status >= 1.:
            self._last_status = now
            state = self.player.snapshot()
            state.update(announce_waypoints=self.engine.announce_waypoints,
                         audio_enabled=self.audio_enabled, audio_device=self.backend.device)
            self._status_pub.publish(String(data=json.dumps(state, ensure_ascii=False)))
            self.diagnostics.report(ASPECT_DEVICE, ERROR if state['error'] else OK,
                                    state['error'] or '音声出力待機中')

    def destroy_node(self):
        self.player.close()
        self._instance_lock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VoiceNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
