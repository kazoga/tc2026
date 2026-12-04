# -*- coding: utf-8 -*-
"""停止中の回避について、AI エージェントへ助言を求める action server.

推論は機上 PC で Codex CLI を起動して行う。応答は数秒から十数秒かかるため、
goal の実行中も購読を止めないよう、callback を並行実行できる構成で動かす。

助言は提案値であり、採用の可否は要求側（route_follower）が決める。本ノードは検証と
クランプを行い、採用できない場合は理由を付けて `advice_valid=false` を返す。
"""

from pathlib import Path
from typing import List, Optional
from collections import deque
from dataclasses import replace
import os
import json
import threading
import tempfile
import time

import cv2
import numpy as np

import rclpy
from cv_bridge import CvBridge
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from tc_diagnostics import DiagnosticReporter, report_alive
from tc_perception_msgs.msg import ObstacleLayerObservation, ObstacleLayers
from tc_route_msgs.action import RequestAvoidanceAdvice
from tc_route_msgs.msg import AvoidanceAdvice

from avoidance_advisor.advice_core import (ACTION_UNKNOWN, AdvicePolicy, AdviceRequest,
                                           advice_schema, build_prompt, parse_advice)
from avoidance_advisor.cli_core import (PROMPT_PLACEHOLDER, STATUS_CANCELED,
                                        STATUS_DONE, STATUS_TIMEOUT, CliConfig,
                                        CliRunner, DEFAULT_COMMAND, CLASSIFICATION_INSTRUCTIONS)
from avoidance_advisor.history_core import PoseSample, build_scan_history, target_view_sequence
from avoidance_advisor.observation_core import layer_observation_error, observed_ranges
from avoidance_advisor.recovery_core import (RECOVERY_INSTRUCTIONS, recovery_schema,
    parse_recovery, build_recovery_prompt, recovery_cli_config)
import math

LAYER_IMAGE_NAME = 'layers.png'
CAMERA_IMAGE_NAME = 'camera.png'

# 不採用の理由のうち、CLI の実行そのものに起因するもの。
REASON_BUSY = 'busy'
REASON_DISABLED = 'disabled'
REASON_TIMEOUT = 'timeout'
REASON_CLI_FAILED = 'cli_failed'
REASON_CANCELED = 'canceled'


class AvoidanceAdvisorNode(Node):
    """回避の助言を返す action server."""

    def __init__(self) -> None:
        super().__init__('avoidance_advisor')

        self.declare_parameter('enabled', True)
        # CLI のコマンド列。`{prompt}` を要求文へ置換する。実行環境に合わせて変更する。
        self.declare_parameter('cli_command', list(DEFAULT_COMMAND))
        self.declare_parameter('cli_timeout_sec', 8.0)
        self.declare_parameter('recovery_model', 'gpt-6.1-sol')
        self.declare_parameter('recovery_reasoning_effort', 'medium')
        self.declare_parameter('recovery_cli_timeout_sec', 28.0)
        # 作業ディレクトリの親。空ならシステムの一時ディレクトリ配下を使う。
        # リポジトリ内で CLI を起動すると、リポジトリの設定や指示を読み込むため避ける。
        self.declare_parameter('workspace_root', '')
        self.declare_parameter('keep_workspace', True)

        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('default_wait_sec', 20.0)
        self.declare_parameter('max_wait_sec', 20.0)
        self.declare_parameter('signal_queue_wait_sec', 60.0)
        # 入力画像をこの時間より古い場合は要求文へ含めない。
        self.declare_parameter('image_max_age_sec', 35.0)
        self.declare_parameter('observation_max_skew_sec', 2.0)
        self.declare_parameter('camera_max_age_sec', 2.0)
        self.declare_parameter('scan_offset_x_m', 0.075)

        self._bridge = CvBridge()
        self._layer_observation: Optional[ObstacleLayerObservation] = None
        self._camera_image: Optional[Image] = None
        self._camera_history = deque(maxlen=96)
        self._scan_history = deque(maxlen=180)
        self._pose_history = deque(maxlen=480)
        self._pose_frame = ''
        self._camera_lock = threading.Lock()

        qos_stream = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                durability=QoSDurabilityPolicy.VOLATILE, depth=1)
        qos_event = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                               durability=QoSDurabilityPolicy.VOLATILE, depth=10)
        callback_group = ReentrantCallbackGroup()

        self.sub_layer_observation = self.create_subscription(
            ObstacleLayerObservation, 'obstacle/layer_observation',
            self._on_layer_observation, qos_stream,
            callback_group=callback_group)
        self.sub_camera = self.create_subscription(
            Image, 'camera/image_raw', self._on_camera_image, qos_stream,
            callback_group=callback_group)
        self.sub_scan_history = self.create_subscription(
            LaserScan, 'scan', self._on_scan_history, qos_stream, callback_group=callback_group)
        self.sub_pose_history = self.create_subscription(
            PoseWithCovarianceStamped, 'localization/pose_enu', self._on_pose_history,
            qos_stream, callback_group=callback_group)

        self.pub_advice = self.create_publisher(AvoidanceAdvice, 'avoidance_advice',
                                                qos_event)

        self._runner = CliRunner(self._cli_config())
        self._recovery_runner = CliRunner(recovery_cli_config(
            self._cli_config(), str(self.get_parameter("recovery_model").value),
            str(self.get_parameter("recovery_reasoning_effort").value),
            float(self.get_parameter("recovery_cli_timeout_sec").value)))
        self._server = ActionServer(
            self, RequestAvoidanceAdvice, 'request_avoidance_advice',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=callback_group)

        self._diagnostics = DiagnosticReporter(self)
        report_alive(self._diagnostics)
        self.get_logger().info(
            'avoidance_advisor を開始した。作業ディレクトリ=%s' % self._workspace_root())

    # ========================= 設定 =========================
    def _workspace_root(self) -> Path:
        configured = str(self.get_parameter('workspace_root').value or '')
        if configured:
            return Path(os.path.expanduser(configured))
        return Path(tempfile.gettempdir()) / 'avoidance_advisor'

    def _cli_config(self) -> CliConfig:
        return CliConfig(
            command=[str(part) for part in self.get_parameter('cli_command').value],
            timeout_sec=float(self.get_parameter('cli_timeout_sec').value),
            workspace_root=self._workspace_root(),
            keep_workspace=bool(self.get_parameter('keep_workspace').value),
        )

    def _policy(self) -> AdvicePolicy:
        return AdvicePolicy(
            min_confidence=float(self.get_parameter('min_confidence').value),
            default_wait_sec=float(self.get_parameter('default_wait_sec').value),
            max_wait_sec=float(self.get_parameter('max_wait_sec').value),
            signal_queue_wait_sec=float(self.get_parameter('signal_queue_wait_sec').value),
        )

    # ========================= 入力 =========================
    def _on_layer_observation(self, msg: ObstacleLayerObservation) -> None:
        self._layer_observation = msg

    def _on_camera_image(self, msg: Image) -> None:
        with self._camera_lock:
            self._camera_image = msg
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            previous = self._camera_history[-1] if self._camera_history else None
            last = (previous.header.stamp.sec + previous.header.stamp.nanosec * 1e-9
                    if previous is not None else None)
            if last is None or stamp < last or stamp - last >= .4:
                if last is not None and stamp < last:
                    self._camera_history.clear()
                self._camera_history.append(msg)

    def _on_scan_history(self, msg: LaserScan) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if stamp <= 0 or not 0 <= now-stamp <= 1.0:
            return
        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = (np.isfinite(ranges) & (ranges >= max(.15, msg.range_min))
                 & (ranges <= min(8., msg.range_max)) & (np.abs(angles) <= math.pi/2))
        points = np.column_stack((ranges[valid]*np.cos(angles[valid])
                                  + float(self.get_parameter('scan_offset_x_m').value),
                                  ranges[valid]*np.sin(angles[valid])))
        with self._camera_lock:
            if self._scan_history and stamp < self._scan_history[-1][0]:
                self._scan_history.clear()
            if not self._scan_history or stamp-self._scan_history[-1][0] >= .25:
                self._scan_history.append((stamp, points))

    def _on_pose_history(self, msg: PoseWithCovarianceStamped) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        values = (stamp, p.x, p.y, q.x, q.y, q.z, q.w)
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if (not all(math.isfinite(v) for v in values) or stamp <= 0
                or not msg.header.frame_id or norm <= 1e-12):
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y)/norm, 1-2*(q.y*q.y+q.z*q.z)/norm)
        with self._camera_lock:
            if self._pose_frame != msg.header.frame_id or (self._pose_history and stamp < self._pose_history[-1].stamp):
                self._pose_history.clear()
                self._scan_history.clear()
            self._pose_frame = msg.header.frame_id
            if not self._pose_history or stamp-self._pose_history[-1].stamp >= .1:
                self._pose_history.append(PoseSample(stamp, p.x, p.y, yaw))

    # ========================= action =========================
    def _on_goal(self, goal_request) -> GoalResponse:
        if not bool(self.get_parameter('enabled').value):
            self.get_logger().warn('助言は無効化されている。要求を拒否する。')
            return GoalResponse.REJECT
        if self._runner.busy or self._recovery_runner.busy:
            self.get_logger().warn('前の問い合わせが実行中のため要求を拒否する。')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        self.get_logger().info('助言の要求が取り消された。CLI を終了する。')
        # 実行callbackが自身のinvocationを取り消す。遅着した古いgoalのcancelで
        # 次の場面の推論を終了させない。
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        goal = goal_handle.request
        started = time.monotonic()
        # ROSメッセージは受信後に変更しない。参照を固定して同じ要求の観測を保存する。
        observation = self._layer_observation
        now = self.get_clock().now().nanoseconds * 1e-9
        reason = layer_observation_error(observation, now)
        if reason:
            return self._finish(goal_handle, None, reason, '')
        layers, layer_image = observation.layers, observation.image
        camera_image = self._camera_image
        with self._camera_lock:
            history = list(self._camera_history)
            if self._camera_image is not None and (not history or history[-1] is not self._camera_image):
                history.append(self._camera_image)
            camera_frames = self._select_camera_history(history)
            scans, poses = list(self._scan_history), list(self._pose_history)
        if not camera_frames and camera_image is not None:
            camera_frames = [camera_image]
        camera_image = camera_frames[-1] if camera_frames else None
        request = self._build_request(goal, layers)

        files = {}
        layer_name = self._encode_image(layer_image, files, LAYER_IMAGE_NAME)
        camera_name = self._encode_image(camera_image, files, CAMERA_IMAGE_NAME)
        if (not layer_name or not camera_name or layers is None or not layers.layers
                or not any(layer.point_count > 0 for layer in layers.layers)):
            return self._finish(goal_handle, None, 'missing_or_stale_observation', '')
        if self._message_age_sec(camera_image) > float(self.get_parameter('camera_max_age_sec').value):
            return self._finish(goal_handle, None, 'stale_camera', '')
        stamps = [camera_image.header.stamp.sec + camera_image.header.stamp.nanosec * 1e-9]
        stamps.extend(stamp for bounds in observed_ranges(layers) for stamp in bounds)
        if max(stamps) - min(stamps) > float(self.get_parameter('observation_max_skew_sec').value):
            return self._finish(goal_handle, None, 'observation_time_mismatch', '')
        recovery = getattr(goal, 'purpose', '') == 'recovery'
        files['advice_schema.json'] = json.dumps(recovery_schema() if recovery else advice_schema()).encode('utf-8')
        files['classification_instructions.txt'] = (RECOVERY_INSTRUCTIONS if recovery else CLASSIFICATION_INSTRUCTIONS).encode('utf-8')
        camera_history = []
        for message, name in zip(camera_frames[:-1], ('camera_older.png', 'camera_before.png', 'camera_approach.png')):
            if self._encode_image(message, files, name):
                camera_history.append((name, self._message_age_sec(message)))
        camera_history.append((CAMERA_IMAGE_NAME, self._message_age_sec(camera_image)))
        now = self.get_clock().now().nanoseconds*1e-9
        stamps = [m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in history]
        target_views = target_view_sequence(scans,poses,now,stamps)
        extra_lines=[]
        names = ('camera_target_before.png', 'camera_target.png') if len(target_views)>1 else ('camera_target.png',)
        for target_view, name in zip(target_views, names):
            message = min(history,key=lambda m:abs(m.header.stamp.sec+m.header.stamp.nanosec*1e-9-target_view['stamp']))
            if all(abs(self._message_age_sec(message)-age)>.8 for _,age in camera_history):
                if self._encode_image(message,files,name):
                    camera_history.append((name,self._message_age_sec(message)))
                    extra_lines += [f'{name} spatial_candidate={json.dumps(target_view)}',
                        'The extra frame is selected by a static-position hypothesis with supporting LiDAR '
                        'returns, not a confirmed object ID. Check recent people/robot motion before assigning it.']
        camera_history.sort(key=lambda item:-item[1])
        history_png, history_lines, history_trace = build_scan_history(
            scans, poses, now)
        if history_png is not None:
            files['scan_history.png'] = history_png
        request = replace(request, context_lines=list(request.context_lines)+history_lines+extra_lines)
        files['observations.json'] = json.dumps({
            'camera_stamp': camera_image.header.stamp.sec + camera_image.header.stamp.nanosec * 1e-9,
            'lidar_stamp': layers.header.stamp.sec + layers.header.stamp.nanosec * 1e-9,
            'layer_observation_ranges': [
                {'name': layer.name, 'source': layer.source,
                 'start': bounds[0], 'end': bounds[1]}
                for layer, bounds in zip(
                    (layer for layer in layers.layers if layer.point_count > 0),
                    observed_ranges(layers))],
            'camera_history_age_sec': camera_history,
            'scan_history': history_trace,
            'target_views': target_views,
            'layers': list(request.context_lines),
        }, ensure_ascii=False).encode('utf-8')
        if recovery:
            prompt = build_recovery_prompt(goal.context_json, request.context_lines, camera_history)
        else:
            prompt = build_prompt(request, layer_name, camera_name, camera_history)
            if getattr(goal, 'purpose', '') == 'queue_recheck':
                prompt += '\n信号待機列を再評価する。以前の対象の退出を確認できるか答える。\n'+goal.context_json

        self._publish_feedback(goal_handle, 'invoking', started)
        runner = self._recovery_runner if recovery else self._runner
        now = self.get_clock().now().nanoseconds * 1e-9
        reason = layer_observation_error(observation, now)
        if reason:
            return self._finish(goal_handle, None, reason, '')
        if self._message_age_sec(camera_image) > float(self.get_parameter('camera_max_age_sec').value):
            return self._finish(goal_handle, None, 'stale_camera', '')
        invocation = runner.start(prompt, files=files)
        if invocation is None:
            return self._finish(goal_handle, None, REASON_BUSY, '')

        while not invocation.wait(timeout=0.2):
            if goal_handle.is_cancel_requested:
                invocation.cancel()
                invocation.wait(timeout=5.0)
                return self._finish(goal_handle, None, REASON_CANCELED,
                                    invocation.request_id, canceled=True)
            self._publish_feedback(goal_handle, 'invoking', started)

        result = invocation.result
        if goal_handle.is_cancel_requested:
            invocation.cancel()
            return self._finish(goal_handle, None, REASON_CANCELED,
                                invocation.request_id, canceled=True)
        self.get_logger().info(
            '助言の問い合わせが終了した。id=%s status=%s elapsed=%.1fs'
            % (invocation.request_id, result.status, result.elapsed_s))
        self._save_output(invocation.workspace, result.stdout, result.stderr)

        if result.status == STATUS_TIMEOUT:
            return self._finish(goal_handle, None, REASON_TIMEOUT, invocation.request_id)
        if result.status == STATUS_CANCELED:
            return self._finish(goal_handle, None, REASON_CANCELED,
                                invocation.request_id, canceled=True)
        if result.status != STATUS_DONE:
            self.get_logger().warn('CLI が異常終了した: %s' % result.stderr.strip()[:200])
            return self._finish(goal_handle, None, REASON_CLI_FAILED,
                                invocation.request_id)

        self._publish_feedback(goal_handle, 'parsing', started)
        advice, reason = (parse_recovery(result.stdout) if recovery else
                          parse_advice(result.stdout, request, self._policy()))
        if advice is None:
            self.get_logger().warn('助言を採用しない: %s' % reason)
        return self._finish(goal_handle, advice, reason, invocation.request_id)

    # ========================= 補助 =========================
    def _select_camera_history(self, messages):
        """接近中から停止確認までの直前12秒から最大4枚を選ぶ。"""
        usable = [message for message in messages if self._message_age_sec(message) <= 12.0]
        selected = []
        for target_age in (10.0, 6.0, 3.0, 0.0):
            if not usable:
                break
            message = min(usable, key=lambda item: abs(self._message_age_sec(item) - target_age))
            if all(message is not item for item in selected):
                selected.append(message)
        return sorted(selected, key=lambda item: -self._message_age_sec(item))

    def _build_request(self, goal, layers=None) -> AdviceRequest:
        return AdviceRequest(
            waypoint_label=str(goal.waypoint_label),
            front_clearance_m=float(goal.front_clearance_m),
            hint_left_offset_m=float(goal.hint_left_offset_m),
            hint_right_offset_m=float(goal.hint_right_offset_m),
            min_offset_m=float(goal.min_offset_m),
            max_left_offset_m=min(float(goal.waypoint_left_open_m),
                                  float(goal.max_offset_m)),
            max_right_offset_m=min(float(goal.waypoint_right_open_m),
                                   float(goal.max_offset_m)),
            context_lines=self._context_lines(layers),
            signal_queue_stop_ahead_m=float(goal.signal_queue_stop_ahead_m),
        )

    def _context_lines(self, layers=None) -> List[str]:
        """購読した層の観測値を、要求文へ入れる行へ整える.

        書式は lidar_layer_slicer の構造化テキストに合わせる。層が未受信の場合は
        その旨を 1 行で伝え、AI が観測値なしで判断していることを分かるようにする。
        """
        if layers is None:
            observation = self._layer_observation
            layers = observation.layers if observation is not None else None
        if layers is None or not layers.layers:
            return ['layers=unavailable']
        lines = [f'robot_width_m={layers.robot_width_m:.2f} '
                 f'side_margin_m={layers.side_margin_m:.2f} '
                 f'forward_range_m={layers.forward_range_m:.2f} '
                 f'accumulated_frames={layers.accumulated_frames}']
        for layer in layers.layers:
            lines.append(
                f'layer={layer.name} height_m={layer.height_m:.2f} '
                f'source={layer.source} points={layer.point_count} '
                f'nearest_x_m={_fmt(layer.nearest_x_m)} '
                f'required_left_m={_fmt(layer.required_left_offset_m)} '
                f'available_left_m={_fmt(layer.available_left_offset_m)} '
                f'required_right_m={_fmt(layer.required_right_offset_m)} '
                f'available_right_m={_fmt(layer.available_right_offset_m)}')
        return lines

    def _encode_image(self, message: Optional[Image], files: dict,
                      name: str) -> Optional[str]:
        """画像を PNG へ符号化して作業ディレクトリへ置くファイルに加える.

        受信していない、または古い画像は要求文へ含めない。古い画像を渡すと、
        現在の状況と異なる場面で判断させることになる。
        """
        if message is None:
            return None
        age = self._message_age_sec(message)
        if age > float(self.get_parameter('image_max_age_sec').value):
            self.get_logger().warn(f'{name} が古いため要求文へ含めない: {age:.1f}s')
            return None
        try:
            if message.encoding.lower() in ('yuyv', 'yuv422_yuy2'):
                raw = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
                packed = raw[:, :message.width * 2].reshape(message.height, message.width, 2)
                image = cv2.cvtColor(packed, cv2.COLOR_YUV2BGR_YUY2)
            else:
                image = self._bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except Exception as error:
            self.get_logger().warn(f'{name} を変換できない: {error}')
            return None
        success, buffer = cv2.imencode('.png', np.asarray(image))
        if not success:
            return None
        files[name] = buffer.tobytes()
        return name

    def _message_age_sec(self, message) -> float:
        stamp = message.header.stamp
        sent = stamp.sec + stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - sent
        if sent <= 0.0 or age < -0.2:
            return float('inf')
        return max(age, 0.0)

    def _save_output(self, workspace: Path, stdout: str, stderr: str) -> None:
        """CLI の出力を作業ディレクトリへ残す（事後の確認用）."""
        try:
            (workspace / 'stdout.txt').write_text(stdout or '', encoding='utf-8')
            if stderr:
                (workspace / 'stderr.txt').write_text(stderr, encoding='utf-8')
        except OSError as error:
            self.get_logger().warn(f'CLI の出力を保存できない: {error}')

    def _publish_feedback(self, goal_handle, phase: str, started: float) -> None:
        feedback = RequestAvoidanceAdvice.Feedback()
        feedback.phase = phase
        feedback.elapsed_s = float(time.monotonic() - started)
        goal_handle.publish_feedback(feedback)

    def _finish(self, goal_handle, advice, reason: str, request_id: str,
                canceled: bool = False):
        """action の result を組み立て、助言を topic へも配信する."""
        result = RequestAvoidanceAdvice.Result()
        message = AvoidanceAdvice()
        message.header.stamp = self.get_clock().now().to_msg()
        message.request_id = request_id
        if advice is not None:
            message.action = int(advice.action)
            message.side = int(advice.side)
            message.offset_m = float(advice.offset_m)
            message.wait_sec = float(advice.wait_sec)
            message.is_moving = bool(advice.is_moving)
            message.confidence = float(advice.confidence)
            message.obstacle_class = advice.obstacle_class
            message.rationale = advice.rationale
            message.signal_wait_queue = advice.signal_wait_queue
            message.nearby_actor_possible = advice.nearby_actor_possible
            message.previous_actor_absent = advice.previous_actor_absent
            message.recovery_plan_json = advice.recovery_plan_json
        else:
            message.action = ACTION_UNKNOWN
        result.advice = message
        result.advice_valid = advice is not None
        result.failure_reason = '' if advice is not None else reason
        self.pub_advice.publish(message)
        if canceled:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result


def _fmt(value: float) -> str:
    """inf を文字列として扱えるよう整える."""
    return 'inf' if not np.isfinite(value) else f'{value:.2f}'


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AvoidanceAdvisorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
