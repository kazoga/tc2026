"""FAST-LIO点群を地図照合し、GNSS系と同じENU pose接口へ出力する。"""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import fields
import json
import math
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, NavSatFix
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from rtk_gps_um982_msgs.msg import RtkStatus
from tc_diagnostics import DiagnosticReporter, report_alive, ASPECT_QUALITY, OK, WARN
from geo_pose_converter.geo_core import LlhPoint, ProjectionConfig, llh_to_enu

from .registration import Engine, load_manifest
from .gnss_seed import seed_rejection
from .rtk_hybrid import RtkPrimaryArbitrator, RtkPrimaryConfig, rtk_quality_rejection
from .tracker import QualityConfig, Tracker


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9


def stamp_key(msg):
    return msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec


def transform(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    a = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(a).all() or not .99 < np.linalg.norm(a) < 1.01:
        raise ValueError('Invalid pose quaternion')
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(a).as_matrix()
    t[:3, 3] = [p.x, p.y, p.z]
    if not np.isfinite(t).all():
        raise ValueError('Invalid pose position')
    return t


def base_at_stamp(odoms, key, engine):
    """同じ連続区間内の車軸中心姿勢をGNSS観測時刻へ補間する。"""
    if key in odoms:
        return engine.base_pose(odoms[key][1])
    before = max((k for k in odoms if k < key), default=None)
    after = min((k for k in odoms if k > key), default=None)
    if before is None or after is None:
        return None
    left = engine.base_pose(odoms[before][1])
    right = engine.base_pose(odoms[after][1])
    weight = (key - before) / (after - before)
    base = np.eye(4)
    base[:3, 3] = left[:3, 3] + weight * (right[:3, 3] - left[:3, 3])
    rotations = Rotation.from_matrix([left[:3, :3], right[:3, :3]])
    base[:3, :3] = Slerp([0., 1.], rotations)(weight).as_matrix()
    return base


class Localizer(Node):
    def __init__(self, **kwargs):
        super().__init__('icp_localization', **kwargs)
        values = {k: self.declare_parameter(k, v).value for k, v in dict(
            map_manifest='', backend_python_path='', origin_latitude=0., origin_longitude=0.,
            origin_altitude=0., map_yaw_offset_rad=0., map_frame_id='map', datum='WGS84',
            base_imu_xyz=[0., 0., .6], base_imu_rpy_deg=[0., 0., 0.],
            antenna_xyz=[0., 0., .7], gnss_heading_offset_deg=180., publish_base_tf=True,
            initialize_from_gnss=True, gnss_seed_quality='receiver_covariance').items()}
        self.projection = ProjectionConfig(**{k: values[k] for k in (
            'origin_latitude', 'origin_longitude', 'origin_altitude', 'map_yaw_offset_rad',
            'map_frame_id', 'datum')})
        self.heading_offset = values['gnss_heading_offset_deg']
        self.initialize_from_gnss = values['initialize_from_gnss']
        self.gnss_seed_quality = values['gnss_seed_quality']
        if self.gnss_seed_quality not in ('receiver_covariance', 'fix_hdop'):
            raise ValueError('Unknown gnss_seed_quality policy')
        self.core = Tracker(QualityConfig(**{
            f.name: self.declare_parameter('quality.'+f.name, getattr(QualityConfig(), f.name)).value
            for f in fields(QualityConfig)}))
        self.rtk_hybrid = RtkPrimaryArbitrator(RtkPrimaryConfig(**{
            f.name: self.declare_parameter('rtk_primary.'+f.name, getattr(RtkPrimaryConfig(), f.name)).value
            for f in fields(RtkPrimaryConfig)}))
        base_imu = np.eye(4)
        base_imu[:3, :3] = Rotation.from_euler('xyz', values['base_imu_rpy_deg'], degrees=True).as_matrix()
        base_imu[:3, 3] = values['base_imu_xyz']
        self.engine = Engine(load_manifest(values['map_manifest'], vars(self.projection)),
                             base_imu, values['antenna_xyz'], values['backend_python_path'])
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='icp')
        self.future = None
        self.odoms, self.clouds, self.fixes, self.statuses = {}, {}, {}, {}
        self.latest = None
        self.wheel_twist = None
        self.rtk_stamp = None
        self.estimate_stamp = None
        self.estimate_source = 'NONE'
        self.manual_initialization = False
        self.pending_seed_raw = None
        self.pending_seed = None
        self.pending_seed_deadline = math.inf
        self.last_lio_receive = -math.inf
        self.previous_state = None
        self.last_ros = self.ros_now()
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/localization/pose_enu', 10)
        # JSON診断のみ。走行許可や速度指令として購読させない。
        self.status_pub = self.create_publisher(String, '/localization/icp_status', 1)
        self.tf = TransformBroadcaster(self) if values['publish_base_tf'] else None
        self.create_subscription(Odometry, '/lio/odometry_raw', self.on_lio, 10)
        if self.rtk_hybrid.config.enabled:
            self.create_subscription(Odometry, '/ypspur_ros/odom', self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/cloud_registered_body', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 1)
        self.create_subscription(NavSatFix, '/rtk_gps/fix', self.on_fix, 10)
        self.create_subscription(RtkStatus, '/rtk_gps/rtk_status', self.on_status, 10)
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02, self.tick, clock=self.clock)
        self.last_status = -math.inf
        self.diagnostics = DiagnosticReporter(self)
        report_alive(self.diagnostics, '固定地図ICP自己位置推定')

    def ros_now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def fresh(self, msg, maximum=.3):
        return -.05 <= self.ros_now()-stamp(msg) <= maximum

    @staticmethod
    def trim(buffer, maximum=20):
        while len(buffer) > maximum:
            del buffer[min(buffer)]

    def on_initialpose(self, msg):
        if msg.header.frame_id != self.projection.map_frame_id:
            self.get_logger().warning('initialpose rejected: map frame mismatch')
            return
        try:
            seed = transform(msg) @ self.engine.base_imu
        except ValueError as e:
            self.get_logger().warning(str(e))
            return
        self.core.clear('manual_initial_pose')
        if getattr(self, 'rtk_hybrid', None) is not None and self.rtk_hybrid.config.enabled:
            self.rtk_hybrid.clear_for_manual_pose()
        self.pending_seed_raw = None
        self.manual_initialization = True
        self.pending_seed = seed
        self.pending_seed_deadline = math.inf
        self.clouds.clear()

    def invalidate_lio(self, reason, *, reset_rtk=True):
        self.core.clear(reason)
        if getattr(self, 'rtk_hybrid', None) is not None and self.rtk_hybrid.config.enabled:
            if reset_rtk:
                baseline = self.rtk_hybrid.baseline
                baseline.reset_stream()
                self.rtk_hybrid = RtkPrimaryArbitrator(self.rtk_hybrid.config, baseline=baseline)
            else:
                self.rtk_hybrid.rtk_lio_anchor = None
                self.rtk_hybrid.held_prediction = None
        self.manual_initialization = False
        self.pending_seed = self.latest = None
        self.odoms.clear()
        self.clouds.clear()

    def on_lio(self, msg):
        if msg.child_frame_id != 'body' or not self.fresh(msg):
            return
        try:
            raw = transform(msg)
        except ValueError:
            self.invalidate_lio('invalid_lio_pose', reset_rtk=False)
            return
        t = stamp(msg)
        if self.latest:
            old_msg, old_raw = self.latest
            dt = t-stamp(old_msg)
            if dt <= 0:
                return
            d = np.linalg.inv(old_raw) @ raw
            if (msg.header.frame_id != old_msg.header.frame_id or dt > .5
                    or np.linalg.norm(d[:3, 3]) > 3*dt+.05
                    or Rotation.from_matrix(d[:3, :3]).magnitude() > 2*dt+.05):
                self.invalidate_lio('lio_discontinuity_wait_gnss_fix' if self.initialize_from_gnss
                                    else 'lio_discontinuity_set_initialpose', reset_rtk=False)
        self.latest = (msg, raw)
        self.last_lio_receive = time.monotonic()
        self.odoms[stamp_key(msg)] = (msg, raw)
        self.trim(self.odoms)
        if getattr(self, 'rtk_hybrid', None) is not None and self.rtk_hybrid.config.enabled:
            for key in sorted(self.fixes.keys() & self.statuses.keys()):
                if key <= stamp_key(msg):
                    self.match_fix(key)
        self.submit()
        self.publish_pose()

    def on_wheel(self, msg):
        if msg.child_frame_id != 'base_link' or not self.fresh(msg, .15):
            return
        if self.wheel_twist is None or stamp(msg) > stamp(self.wheel_twist):
            self.wheel_twist = msg

    def on_cloud(self, msg):
        if msg.header.frame_id != 'body' or not self.fresh(msg):
            return
        self.clouds[stamp_key(msg)] = (time.monotonic(), msg)
        self.trim(self.clouds, 3)
        self.submit()

    def on_fix(self, msg):
        self.fixes[stamp_key(msg)] = msg
        self.trim(self.fixes)
        self.match_fix(stamp_key(msg), wait_for_lio=True)

    def on_status(self, msg):
        self.statuses[stamp_key(msg)] = msg
        self.trim(self.statuses)
        self.match_fix(stamp_key(msg), wait_for_lio=True)

    def _base_xy_from_gnss(self, ant_xy, yaw, lio_base):
        """現在の車体ロール・ピッチ（未確定時は水平近似）でアンテナ位置を車軸中心へ換算する。"""
        if self.core.localized and lio_base is not None:
            predicted = self.core.predict(lio_base @ self.engine.base_imu)
            if predicted is not None:
                base = self.engine.base_pose(predicted)
                old_yaw = math.atan2(base[1, 0], base[0, 0])
                rot = Rotation.from_euler('z', yaw - old_yaw).as_matrix() @ base[:3, :3]
                return ant_xy - (rot @ self.engine.antenna)[:2]
        rot = Rotation.from_euler('z', yaw).as_matrix()
        return ant_xy - (rot @ self.engine.antenna)[:2]

    def match_fix(self, key, *, wait_for_lio=False):
        if key not in self.fixes or key not in self.statuses:
            return
        f, s = self.fixes[key], self.statuses[key]
        rtk_hybrid = getattr(self, 'rtk_hybrid', None)
        rtk_enabled = rtk_hybrid is not None and rtk_hybrid.config.enabled
        fresh_pair = self.fresh(f) and self.fresh(s)
        if rtk_enabled and not fresh_pair:
            rtk_hybrid.baseline.reset_stream()

        lio_base = None
        if rtk_enabled and fresh_pair:
            rtk_rej = rtk_quality_rejection(f, s, rtk_hybrid.config)
            if rtk_rej is None:
                if (wait_for_lio and self.latest is not None
                        and key > stamp_key(self.latest[0]) and self.fresh(f, .12)
                        and self.fresh(self.latest[0], .2)):
                    return
                if self.latest is not None and self.fresh(self.latest[0]):
                    lio_base = base_at_stamp(self.odoms, key, self.engine)
        del self.fixes[key], self.statuses[key]
        if rtk_enabled and fresh_pair:
            now = time.monotonic()
            was_active = rtk_hybrid.active
            rtk_rej = rtk_hybrid.baseline.reject(now, stamp(f), float(s.baseline_length_m), rtk_rej)
            if rtk_rej is not None:
                rtk_hybrid.observe_rtk(now, stamp(f), None, None, rtk_rej)
            else:
                point = llh_to_enu(LlhPoint(f.latitude, f.longitude, self.projection.origin_altitude), self.projection)
                yaw = math.radians(90 - s.heading_deg + self.heading_offset) - self.projection.map_yaw_offset_rad
                ant_xy = np.array([point.x, point.y], dtype=float)
                base_xy = self._base_xy_from_gnss(ant_xy, yaw, lio_base)
                rtk_hybrid.observe_rtk(now, stamp(f), base_xy, yaw, None, lio_base, stamp(f))
                # RTK優先走行中に裏のICPが未確定・長期未照合なら再シードを供給する。
                if rtk_hybrid.last_rtk_stamp == stamp(f):
                    self.rtk_stamp = f.header.stamp
                if (lio_base is not None and self.initialize_from_gnss and self.pending_seed is None
                        and (self.core.localized or not self.manual_initialization)
                        and rtk_hybrid.last_rtk_stamp == stamp(f)
                        and rtk_hybrid.should_reseed_icp(now, self.core.state(now))):
                    try:
                        self.pending_seed = self.engine.seed(np.array([point.x, point.y, yaw]))
                        self.pending_seed_raw = lio_base @ self.engine.base_imu
                        self.pending_seed_deadline = now + .3
                    except ValueError as e:
                        self.core.reason = str(e)
            if rtk_hybrid.active or was_active:
                self.publish_pose()

        # 位置が無効な間はFIXから初期化する。追跡中の推定値や手動候補は置き換えない。
        if (not self.initialize_from_gnss or self.core.pose is not None or self.pending_seed is not None
                or not fresh_pair):
            return
        if rtk_enabled and rtk_rej is not None:
            self.core.reason = rtk_rej
            return
        if rtk_enabled and lio_base is None:
            return
        rejection = seed_rejection(f, s, self.gnss_seed_quality)
        if rejection:
            self.core.reason = rejection
            return
        point = llh_to_enu(LlhPoint(f.latitude, f.longitude, self.projection.origin_altitude), self.projection)
        yaw = math.radians(90-s.heading_deg+self.heading_offset)-self.projection.map_yaw_offset_rad
        try:
            self.pending_seed = self.engine.seed(np.array([point.x, point.y, yaw]))
            self.pending_seed_raw = lio_base @ self.engine.base_imu if lio_base is not None else None
            self.pending_seed_deadline = time.monotonic()+.3
        except ValueError as e:
            self.core.reason = str(e)

    def submit(self):
        if self.future is not None:
            return
        common = self.clouds.keys() & self.odoms.keys()
        if not common:
            return
        key = max(common)
        received, cloud = self.clouds.pop(key)
        msg, raw = self.odoms[key]
        self.clouds = {k: v for k, v in self.clouds.items() if k > key}
        if not self.fresh(cloud):
            return
        if self.pending_seed is not None:
            if time.monotonic() > self.pending_seed_deadline:
                self.pending_seed = None
                return
            reference = self.pending_seed_raw if self.pending_seed_raw is not None else raw
            self.core.seed(self.pending_seed, reference)
            self.pending_seed = None
        seed = self.core.predict(raw)
        if seed is None:
            return
        initial = not self.core.localized
        def run():
            points = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
            return self.engine.register(points, seed, initial)
        self.job = (received, msg, raw, self.core.generation)
        self.future = self.pool.submit(run)

    def tick(self):
        now, ros = time.monotonic(), self.ros_now()
        if ros < self.last_ros-.05:
            self.invalidate_lio('ros_clock_reset_wait_gnss_fix' if self.initialize_from_gnss
                                else 'ros_clock_reset_set_initialpose')
            self.fixes.clear()
            self.statuses.clear()
            self.wheel_twist = self.rtk_stamp = self.estimate_stamp = None
            self.estimate_source = 'NONE'
        self.last_ros = ros
        if self.future is not None and self.future.done():
            received, msg, raw, generation = self.job
            try:
                pose, metrics = self.future.result()
                if self.core.result(now, received, stamp(msg), generation, pose, raw, metrics):
                    self.manual_initialization = False
                    self.publish_pose()
            except Exception as e:
                if generation == self.core.generation:
                    self.core.reason = 'registration_error: '+str(e)
            self.future = None
            self.submit()
        if self.rtk_hybrid.config.enabled:
            for key in sorted(self.fixes.keys() & self.statuses.keys()):
                self.match_fix(key, wait_for_lio=True)
            if self.rtk_hybrid.active and self.rtk_hybrid.rtk_lio_anchor is None:
                self.publish_pose()
        if now-self.last_status < .1:
            return
        self.last_status = now
        icp_state = self.core.state(now)
        lio_fresh = self.latest is not None and now-self.last_lio_receive <= .3 and self.fresh(self.latest[0])
        rtk_enabled = self.rtk_hybrid.config.enabled
        if (rtk_enabled and self.estimate_source == 'RTK' and self.rtk_hybrid.active
                and self.estimate_stamp is not None
                and ros - self.estimate_stamp <= self.rtk_hybrid.config.rtk_timeout_s
                and now - self.rtk_hybrid.last_good_mono <= self.rtk_hybrid.config.rtk_timeout_s):
            state = 'RTK_TRACKING'
            reason = self.rtk_hybrid.reason
            has_pose = True
        elif not lio_fresh:
            state = 'NO_LIO'
            reason = self.core.reason
            has_pose = False
        else:
            state = icp_state
            reason = self.core.reason
            has_pose = bool(self.core.localized)
        status = dict(state=state, reason=reason,
                      has_pose=has_pose,
                      estimate_stamp_s=self.estimate_stamp if has_pose else None,
                      map_correction_age_s=now-self.core.last_accepted if self.core.localized else None,
                      metrics={k: v for k, v in self.core.metrics.items() if math.isfinite(v)})
        if rtk_enabled:
            rtk_age = self.rtk_hybrid.rtk_age_s(now)
            status.update(
                rtk_primary_enabled=True,
                pose_source=self.estimate_source if has_pose else 'NONE',
                icp_state=icp_state,
                rtk_reason=self.rtk_hybrid.reason,
                rtk_age_s=rtk_age,
                blend_offset_m=self.rtk_hybrid.blend_offset_m,
                **self.rtk_hybrid.baseline.diagnostics(),
            )
            if math.isfinite(self.rtk_hybrid.rtk_icp_diff_m):
                status['rtk_icp_diff_m'] = self.rtk_hybrid.rtk_icp_diff_m
            if math.isfinite(self.rtk_hybrid.rtk_icp_yaw_diff_deg):
                status['rtk_icp_yaw_diff_deg'] = self.rtk_hybrid.rtk_icp_yaw_diff_deg
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
        self.diagnostics.report(ASPECT_QUALITY, OK if status['state'] in ('ICP_TRACKING', 'RTK_TRACKING') else WARN,
                                status['state']+': '+status['reason'], values=status['metrics'])
        current = (status['state'], status['reason'])
        if current != self.previous_state:
            self.get_logger().info(': '.join(current))
            self.previous_state = current

    def _fallback_base_pose_from_anchors(self, base_xy, yaw):
        """ICP未確定時にbase_anchorsからZ・roll・pitchを補完したbase_link姿勢を返す。"""
        ant_xy = base_xy + (Rotation.from_euler('z', yaw).as_matrix() @ self.engine.antenna)[:2]
        try:
            imu_seed = self.engine.seed(np.array([ant_xy[0], ant_xy[1], yaw]))
        except ValueError:
            return None
        return self.engine.base_pose(imu_seed)

    def _wheel_prediction(self):
        wheel = self.wheel_twist
        if wheel is None or not self.fresh(wheel, .15):
            return None
        arb = self.rtk_hybrid
        dt = stamp(wheel) - arb.last_rtk_stamp
        if not 0.0 < dt <= min(.15, arb.config.rtk_timeout_s):
            return None
        twist = wheel.twist.twist
        speed, yaw_rate = twist.linear.x, twist.angular.z
        if (not math.isfinite(speed) or not math.isfinite(yaw_rate)
                or abs(speed) > arb.config.max_step_speed_mps
                or abs(yaw_rate) > math.radians(arb.config.max_yaw_rate_deg_s)):
            return None
        return speed * dt, yaw_rate * dt

    def publish_pose(self):
        now = time.monotonic()
        msg = raw = None
        if (self.latest is not None and now - self.last_lio_receive <= .3
                and self.fresh(self.latest[0])):
            msg, raw = self.latest
        arb = self.rtk_hybrid
        rtk_without_lio = msg is None or arb.rtk_lio_anchor is None
        wheel_delta = self._wheel_prediction() if arb.active and rtk_without_lio else None
        if not arb.config.enabled:
            if msg is None or not self.core.localized:
                return
            pose = self.engine.base_pose(self.core.predict(raw))
            source = 'ICP'
        else:
            icp_base = self.engine.base_pose(self.core.predict(raw)) if msg is not None and self.core.localized else None
            pose, source = arb.select_pose(
                now, icp_base, self.core.state(now),
                self.engine.base_pose(raw) if msg is not None else None,
                stamp(msg) if msg is not None else None,
                fallback_base_pose_fn=self._fallback_base_pose_from_anchors,
                wheel_delta=wheel_delta)
            if pose is None:
                return

        header_stamp = msg.header.stamp if msg is not None else None
        if source == 'RTK' and rtk_without_lio:
            header_stamp = self.wheel_twist.header.stamp if wheel_delta is not None else self.rtk_stamp
        if header_stamp is None:
            return
        estimate_stamp = header_stamp.sec + header_stamp.nanosec * 1e-9
        if self.estimate_stamp is not None and estimate_stamp <= self.estimate_stamp:
            return

        if source == 'RTK':
            age = arb.rtk_age_s(now) or 0.
            cov_diag = [.15**2 + .04*age]*3 + [(math.radians(2)**2) + .001*age]*3
        else:
            age = max(0., now - self.core.last_accepted)
            cov_diag = [.3**2 + .04*age]*3 + [(math.radians(3)**2) + .001*age]*3
        self.estimate_stamp = estimate_stamp
        self.estimate_source = source
        out = PoseWithCovarianceStamped()
        out.header.stamp, out.header.frame_id = header_stamp, self.projection.map_frame_id
        p, q = out.pose.pose.position, out.pose.pose.orientation
        p.x, p.y, p.z = map(float, pose[:3, 3])
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(pose[:3, :3]).as_quat())
        # 工学的な参考値。絶対位置誤差の推定共分散ではない。
        out.pose.covariance = np.diag(cov_diag).ravel().tolist()
        self.pub.publish(out)
        if self.tf:
            tf = TransformStamped()
            tf.header, tf.child_frame_id = out.header, 'base_link'
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p.x, p.y, p.z
            tf.transform.rotation = q
            self.tf.sendTransform(tf)

    def destroy_node(self):
        self.pool.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Localizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
