"""開始点変更に使う停止・受信鮮度・距離の検証。走行指令は生成しない。"""
import math
import threading
import time


class ResumeGuard:
    def __init__(self, clock=time.monotonic, ros_clock=None):
        self.clock, self.ros_clock = clock, ros_clock
        self._lock = threading.RLock()
        self._samples = {}
        self._stationary_since = {}

    def _receive(self, name, msg, velocities=None):
        with self._lock:
            now = self.clock()
            previous = self._samples.get(name)
            self._samples[name] = (now, msg)
            if velocities is not None:
                stopped = all(math.isfinite(v) and abs(v) <= 0.03 for v in velocities)
                if not stopped:
                    self._stationary_since.pop(name, None)
                elif previous is None or now - previous[0] > 1.0:
                    self._stationary_since[name] = now
                else:
                    self._stationary_since.setdefault(name, now)

    def drive(self, msg):
        self._receive('drive', msg, (msg.output_linear_x, msg.output_angular_z))

    def odom(self, msg):
        t = msg.twist.twist
        self._receive('odom', msg, (t.linear.x, t.linear.y, t.angular.z))

    def pose(self, msg):
        self._receive('pose', msg)

    def follower(self, msg):
        self._receive('follower', msg)

    def check(self, route, index):
        with self._lock:
            now = self.clock()
            for name in ('drive', 'odom', 'pose', 'follower'):
                sample = self._samples.get(name)
                if sample is None or now - sample[0] > 1.0:
                    return f'{name} の最新状態が未受信です。停止・自己位置・起動状態を確認してください。'
                if self.ros_clock is not None:
                    stamp = sample[1].header.stamp
                    age = self.ros_clock() - (stamp.sec + stamp.nanosec * 1e-9)
                    if not math.isfinite(age) or not -0.2 <= age <= 1.0:
                        return f'{name} の計測時刻が古いか不正です。'
            if any(now - self._stationary_since.get(key, now) < 0.5 for key in ('drive', 'odom')):
                return '車体を停止してください（速度指令と実速度の両方を確認します）。'
            if self._samples['drive'][1].auto_resume_pending:
                return '自律復帰待ちです。手動モードで停止してから選択してください。'
            if self._samples['drive'][1].mode != 2:
                return '手動モードに切り替えて停止してから開始点を設定してください。'
            if self._samples['follower'][1].route_version != route.version.to_int():
                return '走行側のルート反映を待っています。'
            pose_msg = self._samples['pose'][1]
            if pose_msg.header.frame_id != route.frame_id:
                return '自己位置とルートの座標系が一致しません。'
            pos, wp = pose_msg.pose.pose.position, route.waypoints[index]
            distance = math.hypot(wp.pose.x - pos.x, wp.pose.y - pos.y)
            if not wp.has_pose_enu or not math.isfinite(distance) or distance > 30.0:
                return '開始点は現在位置から30 m以内の有効な座標を選択してください。'
            return ''
