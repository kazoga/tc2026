"""RTK優先・非FIX時ICP補完のハイブリッド自己位置調停（ROS非依存コア）。"""
from dataclasses import dataclass
import math
from typing import Callable

import numpy as np
from scipy.spatial.transform import Rotation
from .startup_baseline import StartupBaseline


def wrap_angle(angle: float) -> float:
    """角度を [-pi, pi] に正規化する。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_matrix(rot: np.ndarray) -> float:
    return math.atan2(float(rot[1, 0]), float(rot[0, 0]))


def replace_xy_yaw(base_pose: np.ndarray, xy: np.ndarray, yaw: float) -> np.ndarray:
    """元の3D姿勢のZ・roll・pitchを保ちつつ、水平位置XYと方位yawを差し替える。"""
    out = np.array(base_pose, dtype=float, copy=True)
    old_yaw = yaw_from_matrix(out[:3, :3])
    delta_yaw = wrap_angle(yaw - old_yaw)
    out[:3, :3] = Rotation.from_euler('z', delta_yaw).as_matrix() @ out[:3, :3]
    out[0, 3] = float(xy[0])
    out[1, 3] = float(xy[1])
    return out


@dataclass(frozen=True)
class RtkPrimaryConfig:
    """RTK優先切替・品質ゲート・スムーズ遷移のパラメータ。"""

    enabled: bool = False
    min_satellites: int = 15
    max_hdop: float = 1.5
    max_heading_stddev_deg: float = 3.0
    max_correction_age_s: float = 2.0
    baseline_tolerance_m: float = 0.04
    baseline_minimum_m: float = 0.1
    baseline_maximum_m: float = 2.0
    baseline_initialize_s: float = 2.0
    baseline_min_samples: int = 15
    baseline_stable_sigma_m: float = 0.004
    rtk_timeout_s: float = 0.5
    initial_hold_s: float = 0.5
    recovery_hold_s: float = 2.0
    max_step_speed_mps: float = 3.0
    max_step_margin_m: float = 1.5
    max_yaw_rate_deg_s: float = 120.0
    max_yaw_margin_deg: float = 25.0
    blend_speed_mps: float = 0.5
    blend_yaw_rate_deg_s: float = 20.0
    icp_reseed_timeout_s: float = 5.0
    max_lio_predict_s: float = 0.3

    def __post_init__(self):
        positive_floats = (
            self.max_hdop,
            self.max_heading_stddev_deg,
            self.max_correction_age_s,
            self.baseline_tolerance_m,
            self.baseline_minimum_m,
            self.baseline_maximum_m,
            self.baseline_initialize_s,
            self.baseline_stable_sigma_m,
            self.rtk_timeout_s,
            self.max_step_speed_mps,
            self.max_step_margin_m,
            self.max_yaw_rate_deg_s,
            self.max_yaw_margin_deg,
            self.blend_speed_mps,
            self.blend_yaw_rate_deg_s,
            self.icp_reseed_timeout_s,
            self.max_lio_predict_s,
        )
        if any(not math.isfinite(v) or v <= 0 for v in positive_floats):
            raise ValueError('rtk_primary positive thresholds must be positive and finite')
        non_negative = (self.initial_hold_s, self.recovery_hold_s)
        if any(not math.isfinite(v) or v < 0 for v in non_negative):
            raise ValueError('rtk_primary non-negative thresholds must be >= 0 and finite')
        if self.min_satellites < 0:
            raise ValueError('rtk_primary.min_satellites must be >= 0')
        if self.baseline_minimum_m >= self.baseline_maximum_m:
            raise ValueError('baseline physical range must be increasing')
        if not isinstance(self.baseline_min_samples, int) or not 2 <= self.baseline_min_samples <= 1000:
            raise ValueError('baseline_min_samples must be an integer in [2, 1000]')


def rtk_quality_rejection(fix, status, config: RtkPrimaryConfig) -> str | None:
    """RTK観測を主自己位置として採用できるか品質ゲートで判定する。"""
    if status.rtk_state != 4 or fix.status.status < 0:
        return 'rtk_not_fix'
    if not (math.isfinite(fix.latitude) and math.isfinite(fix.longitude)
            and -90.0 <= fix.latitude <= 90.0 and -180.0 <= fix.longitude <= 180.0):
        return 'rtk_invalid_coordinates'
    if int(status.num_satellites) < config.min_satellites:
        return 'rtk_low_satellites'
    hdop = float(status.hdop)
    if not (math.isfinite(hdop) and 0.0 < hdop <= config.max_hdop):
        return 'rtk_high_hdop'
    corr_age = float(status.correction_age_s)
    if not (math.isfinite(corr_age) and 0.0 <= corr_age <= config.max_correction_age_s):
        return 'rtk_stale_correction'
    hdg = float(status.heading_deg)
    hdg_std = float(status.heading_stddev_deg)
    if not (math.isfinite(hdg) and 0.0 <= hdg <= 360.0
            and math.isfinite(hdg_std) and 0.0 < hdg_std <= config.max_heading_stddev_deg):
        return 'rtk_heading_quality'
    bsl = float(status.baseline_length_m)
    if not math.isfinite(bsl) or not config.baseline_minimum_m <= bsl <= config.baseline_maximum_m:
        return 'rtk_baseline_invalid_length'
    return None


class RtkPrimaryArbitrator:
    """RTK良質時はRTKを主出力とし、非FIX・品質低下時はICP/LIOへ滑らかに切り替える。"""

    def __init__(self, config: RtkPrimaryConfig | None = None, baseline=None) -> None:
        self.config = config or RtkPrimaryConfig()
        self.baseline = baseline if baseline is not None else StartupBaseline(self.config)
        self.active: bool = False
        self.ever_output: bool = False
        self.good_since_mono: float | None = None
        self.last_good_mono: float = -math.inf
        self.last_rtk_stamp: float = -math.inf
        self.last_rtk_xy: np.ndarray | None = None
        self.last_rtk_yaw: float | None = None
        self.rtk_lio_anchor: tuple[np.ndarray, float, np.ndarray, float] | None = None
        self.held_prediction: tuple[np.ndarray, float] | None = None
        self.last_observation_stamp = -math.inf
        self.prev_obs: tuple[float, np.ndarray, float] | None = None

        self.pose_source: str = 'NONE'
        self.reason: str = 'rtk_waiting'
        self.output_xy: np.ndarray | None = None
        self.output_yaw: float | None = None
        self.last_select_mono: float | None = None
        self.offset_xy: np.ndarray = np.zeros(2, dtype=float)
        self.offset_yaw: float = 0.0

        self.rtk_icp_diff_m: float = math.nan
        self.rtk_icp_yaw_diff_deg: float = math.nan
        self.blend_offset_m: float = 0.0
        self.last_reseed_mono: float = -math.inf
        self.icp_unconfirmed_since_mono: float | None = None

    def clear_for_manual_pose(self) -> None:
        """手動初期位置の指示時は一時的にRTKホールドとブレンド残差をリセットする。"""
        self.active = False
        self.good_since_mono = None
        self.offset_xy = np.zeros(2, dtype=float)
        self.offset_yaw = 0.0
        self.blend_offset_m = 0.0
        self.output_xy = None
        self.output_yaw = None
        self.last_select_mono = None
        self.pose_source = 'NONE'
        self.reason = 'manual_initial_pose'
        self.baseline.reset_stream()

    def observe_rtk(
        self,
        now_mono: float,
        stamp_s: float,
        rtk_xy: np.ndarray | None,
        rtk_yaw: float | None,
        rejection: str | None,
        lio_base: np.ndarray | None = None,
        lio_stamp_s: float | None = None,
    ) -> bool:
        """RTK観測を評価し、連続品質条件を満たせばRTK優先状態へ遷移する。"""
        if stamp_s <= self.last_observation_stamp:
            return self.active
        self.last_observation_stamp = stamp_s
        if rejection is not None or rtk_xy is None or rtk_yaw is None:
            self.active = False
            self.good_since_mono = None
            self.reason = rejection or 'rtk_invalid'
            return False

        xy = np.asarray(rtk_xy, dtype=float)
        yaw = wrap_angle(float(rtk_yaw))
        if xy.shape != (2,) or not np.isfinite(xy).all() or not math.isfinite(yaw):
            self.active = False
            self.good_since_mono = None
            self.reason = 'rtk_nonfinite'
            return False

        if self.prev_obs is not None:
            old_t, old_xy, old_yaw = self.prev_obs
            dt = stamp_s - old_t
            if dt < 1.0:
                step_m = float(np.linalg.norm(xy - old_xy))
                max_step = self.config.max_step_speed_mps * dt + self.config.max_step_margin_m
                dyaw_deg = abs(math.degrees(wrap_angle(yaw - old_yaw)))
                max_dyaw = self.config.max_yaw_rate_deg_s * dt + self.config.max_yaw_margin_deg
                if step_m > max_step or dyaw_deg > max_dyaw:
                    self.active = False
                    self.good_since_mono = None
                    self.reason = 'rtk_jump_rejected'
                    return False

        if (now_mono - self.last_good_mono > self.config.rtk_timeout_s
                or stamp_s - self.last_rtk_stamp > self.config.rtk_timeout_s):
            self.active = False
            self.good_since_mono = None
        self.held_prediction = None
        self.prev_obs = (stamp_s, xy.copy(), yaw)
        self.last_good_mono = now_mono
        self.last_rtk_stamp = stamp_s
        self.last_rtk_xy = xy.copy()
        self.last_rtk_yaw = yaw
        if lio_base is not None and lio_stamp_s is not None:
            self.rtk_lio_anchor = (xy.copy(), yaw, lio_base.copy(), float(lio_stamp_s))
        else:
            self.rtk_lio_anchor = None

        if self.good_since_mono is None:
            self.good_since_mono = now_mono

        hold = self.config.recovery_hold_s if self.ever_output else self.config.initial_hold_s
        if not self.active:
            if now_mono - self.good_since_mono >= hold:
                self.active = True
                self.reason = 'rtk_ok'
            else:
                self.reason = 'rtk_recovery_hold'
        else:
            self.reason = 'rtk_ok'
        return self.active

    def _predict_rtk_xy_yaw(self, lio_base: np.ndarray | None, lio_stamp_s: float | None) -> tuple[np.ndarray, float]:
        assert self.last_rtk_xy is not None and self.last_rtk_yaw is not None
        xy = self.last_rtk_xy.copy()
        yaw = self.last_rtk_yaw
        if self.rtk_lio_anchor is None or lio_base is None or lio_stamp_s is None:
            return xy, yaw
        a_xy, a_yaw, a_raw, a_stamp = self.rtk_lio_anchor
        dt = float(lio_stamp_s) - a_stamp
        if dt > self.config.max_lio_predict_s and self.held_prediction is not None:
            return self.held_prediction
        if not (0.0 < dt <= self.config.max_lio_predict_s):
            return xy, yaw
        anchor_heading = yaw_from_matrix(a_raw)
        frame_yaw = a_yaw - anchor_heading
        c, s = math.cos(frame_yaw), math.sin(frame_yaw)
        displacement = lio_base[:2, 3] - a_raw[:2, 3]
        pred_xy = a_xy + np.array([[c, -s], [s, c]]) @ displacement
        pred_yaw = wrap_angle(frame_yaw + yaw_from_matrix(lio_base))
        self.held_prediction = (pred_xy, pred_yaw)
        return pred_xy, pred_yaw

    def rtk_age_s(self, now_mono: float) -> float | None:
        if not math.isfinite(self.last_good_mono):
            return None
        return max(0.0, now_mono - self.last_good_mono)

    def should_reseed_icp(self, now_mono: float, icp_state: str) -> bool:
        """RTK優先走行中、裏のICPが未確定または長期LIO予測のままなら再シードを促す。"""
        if not self.active or self.last_rtk_xy is None or self.last_rtk_yaw is None:
            self.icp_unconfirmed_since_mono = None
            return False
        if icp_state == 'ICP_TRACKING':
            self.icp_unconfirmed_since_mono = None
            return False
        if icp_state in ('LIO_PREDICTION', 'INITIALIZING'):
            if self.icp_unconfirmed_since_mono is None:
                self.icp_unconfirmed_since_mono = now_mono
            if now_mono - self.icp_unconfirmed_since_mono < self.config.icp_reseed_timeout_s:
                return False
        elif icp_state != 'WAIT_INITIAL_POSE':
            return False
        if now_mono - self.last_reseed_mono < self.config.icp_reseed_timeout_s:
            return False
        self.last_reseed_mono = now_mono
        return True

    def select_pose(
        self,
        now_mono: float,
        icp_base_pose: np.ndarray | None,
        icp_state: str,
        lio_base: np.ndarray | None = None,
        lio_stamp_s: float | None = None,
        fallback_base_pose_fn: Callable[[np.ndarray, float], np.ndarray | None] | None = None,
        wheel_delta: tuple[float, float] | None = None,
    ) -> tuple[np.ndarray | None, str]:
        """現在の最適ソースを選択し、切替段差をレート制限で平滑化したbase_link姿勢を返す。"""
        if self.active and (now_mono - self.last_good_mono > self.config.rtk_timeout_s):
            self.active = False
            self.good_since_mono = None
            self.reason = 'rtk_timeout'

        # RTK-ICP差の診断を更新
        if (self.last_rtk_xy is not None and self.last_rtk_yaw is not None
                and icp_base_pose is not None and icp_state == 'ICP_TRACKING'
                and now_mono - self.last_good_mono <= self.config.rtk_timeout_s):
            rtk_xy_now, rtk_yaw_now = self._predict_rtk_xy_yaw(lio_base, lio_stamp_s)
            self.rtk_icp_diff_m = float(np.linalg.norm(rtk_xy_now - icp_base_pose[:2, 3]))
            icp_yaw_now = yaw_from_matrix(icp_base_pose[:3, :3])
            self.rtk_icp_yaw_diff_deg = math.degrees(wrap_angle(rtk_yaw_now - icp_yaw_now))
        else:
            self.rtk_icp_diff_m = math.nan
            self.rtk_icp_yaw_diff_deg = math.nan

        target_source = 'NONE'
        target_pose: np.ndarray | None = None

        if self.active and self.last_rtk_xy is not None and self.last_rtk_yaw is not None:
            rtk_xy, rtk_yaw = self._predict_rtk_xy_yaw(lio_base, lio_stamp_s)
            if wheel_delta is not None:
                distance, rotation = wheel_delta
                midpoint_yaw = rtk_yaw + rotation / 2
                rtk_xy += distance * np.sinc(rotation / (2 * np.pi)) * np.array(
                    [math.cos(midpoint_yaw), math.sin(midpoint_yaw)])
                rtk_yaw = wrap_angle(rtk_yaw + rotation)
            if icp_base_pose is not None:
                target_pose = replace_xy_yaw(icp_base_pose, rtk_xy, rtk_yaw)
                target_source = 'RTK'
            elif fallback_base_pose_fn is not None:
                fallback = fallback_base_pose_fn(rtk_xy, rtk_yaw)
                if fallback is not None:
                    target_pose = replace_xy_yaw(fallback, rtk_xy, rtk_yaw)
                    target_source = 'RTK'
        elif icp_base_pose is not None:
            target_pose = np.array(icp_base_pose, dtype=float, copy=True)
            target_source = 'ICP' if icp_state == 'ICP_TRACKING' else 'LIO'

        if target_pose is None or target_source == 'NONE':
            self.pose_source = 'NONE'
            self.blend_offset_m = 0.0
            return None, 'NONE'

        target_xy = target_pose[:2, 3].copy()
        target_yaw = yaw_from_matrix(target_pose[:3, :3])

        # ソース切替時は直前出力との差をオフセットへ移し、C0連続を保つ。
        if self.output_xy is not None and self.output_yaw is not None and self.pose_source != 'NONE':
            if target_source != self.pose_source:
                self.offset_xy = self.output_xy - target_xy
                self.offset_yaw = wrap_angle(self.output_yaw - target_yaw)

        dt = 0.0 if self.last_select_mono is None else max(0.0, min(0.5, now_mono - self.last_select_mono))
        self.last_select_mono = now_mono

        # オフセットを定速でゼロへ減衰させる。
        off_norm = float(np.linalg.norm(self.offset_xy))
        if off_norm > 1e-9 and dt > 0.0:
            shrink = self.config.blend_speed_mps * dt
            if shrink >= off_norm:
                self.offset_xy[:] = 0.0
            else:
                self.offset_xy *= (off_norm - shrink) / off_norm
        yaw_abs = abs(self.offset_yaw)
        if yaw_abs > 1e-9 and dt > 0.0:
            y_shrink = math.radians(self.config.blend_yaw_rate_deg_s) * dt
            if y_shrink >= yaw_abs:
                self.offset_yaw = 0.0
            else:
                self.offset_yaw -= math.copysign(y_shrink, self.offset_yaw)

        out_xy = target_xy + self.offset_xy
        out_yaw = wrap_angle(target_yaw + self.offset_yaw)
        self.output_xy = out_xy.copy()
        self.output_yaw = out_yaw
        self.pose_source = target_source
        self.ever_output = True
        self.blend_offset_m = float(np.linalg.norm(self.offset_xy))

        return replace_xy_yaw(target_pose, out_xy, out_yaw), target_source
