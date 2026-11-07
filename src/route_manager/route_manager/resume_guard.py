"""開始点変更に使う受信鮮度・座標・距離の検証。走行指令は生成しない。"""
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional


@dataclass(frozen=True)
class ResumePolicy:
    """開始点変更の受理条件。ROSパラメータではなく、固定の運用契約。"""

    sample_timeout_sec: float = 1.0
    measurement_timeout_sec: float = 1.0
    future_tolerance_sec: float = 0.2
    max_start_distance_m: float = 30.0


class ResumeGuard:
    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        ros_clock: Optional[Callable[[], float]] = None,
        policy: ResumePolicy = ResumePolicy(),
    ) -> None:
        self.clock, self.ros_clock = clock, ros_clock
        self.policy = policy
        self._lock = threading.RLock()
        self._samples = {}

    def _receive(self, name, msg):
        with self._lock:
            self._samples[name] = (self.clock(), msg)

    def drive(self, msg):
        self._receive('drive', msg)

    def odom(self, msg):
        self._receive('odom', msg)

    def pose(self, msg):
        self._receive('pose', msg)

    def follower(self, msg):
        self._receive('follower', msg)

    def check(self, route, index):
        policy = self.policy
        with self._lock:
            now = self.clock()
            for name in ('drive', 'odom', 'pose', 'follower'):
                sample = self._samples.get(name)
                if sample is None or now - sample[0] > policy.sample_timeout_sec:
                    return f'{name} の最新状態が未受信です。自己位置・起動状態を確認してください。'
                if self.ros_clock is not None:
                    stamp = sample[1].header.stamp
                    age = self.ros_clock() - (stamp.sec + stamp.nanosec * 1e-9)
                    if (not math.isfinite(age)
                            or not -policy.future_tolerance_sec <= age <= policy.measurement_timeout_sec):
                        return f'{name} の計測時刻が古いか不正です。'
            drive = self._samples['drive'][1]
            velocity = self._samples['odom'][1].twist.twist
            if not all(math.isfinite(v) for v in (
                    drive.output_linear_x, drive.output_angular_z,
                    velocity.linear.x, velocity.linear.y, velocity.angular.z)):
                return '速度指令または車輪オドメトリに不正な値があります。'
            if drive.auto_resume_pending:
                return '自律復帰待ちです。復帰の完了または取消後に開始点を設定してください。'
            if drive.mode not in (1, 2):
                return '走行モードが不明です。起動状態を確認してください。'
            if self._samples['follower'][1].route_version != route.version.to_int():
                return '走行側のルート反映を待っています。'
            pose_msg = self._samples['pose'][1]
            if pose_msg.header.frame_id != route.frame_id:
                return '自己位置とルートの座標系が一致しません。'
            pos, wp = pose_msg.pose.pose.position, route.waypoints[index]
            distance = math.hypot(wp.pose.x - pos.x, wp.pose.y - pos.y)
            if (not wp.has_pose_enu or not math.isfinite(distance)
                    or distance > policy.max_start_distance_m):
                return f'開始点は現在位置から{policy.max_start_distance_m:g} m以内の有効な座標を選択してください。'
            return ''
