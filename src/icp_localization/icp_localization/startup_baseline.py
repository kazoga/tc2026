"""起動時の良質な観測から確定し、ノードの生存期間中は固定するアンテナ間隔。"""
from collections import deque
import math

import numpy as np


class StartupBaseline:
    def __init__(self, config):
        self.config = config
        self.reference_m = None
        self.sigma_m = None
        self.samples = deque(maxlen=1000)
        self.last_stamp = None
        self.last_received = None

    def reset_stream(self):
        """時刻・入力の連続性だけをリセットし、確定した基準値は保持する。"""
        self.samples.clear()
        self.last_stamp = self.last_received = None

    def reject(self, now, stamp, value, quality_rejection=None):
        c = self.config
        if not math.isfinite(stamp) or not math.isfinite(now):
            self.samples.clear()
            return 'rtk_baseline_invalid_time'
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return 'rtk_baseline_out_of_order'
        if self.last_stamp is not None and (
                stamp - self.last_stamp > c.rtk_timeout_s
                or now - self.last_received > c.rtk_timeout_s
                or now < self.last_received):
            self.samples.clear()
        self.last_stamp, self.last_received = stamp, now
        if quality_rejection is not None:
            self.samples.clear()
            return quality_rejection
        if not math.isfinite(value) or not c.baseline_minimum_m <= value <= c.baseline_maximum_m:
            self.samples.clear()
            return 'rtk_baseline_invalid_length'
        if self.reference_m is not None:
            return ('rtk_baseline_out_of_range'
                    if abs(value - self.reference_m) > c.baseline_tolerance_m + 1e-12 else None)

        # 離れた観測をまたいで連続安定時間を数えない。
        if self.samples and abs(value - float(np.median([v for _, _, v in self.samples]))) > 3 * c.baseline_stable_sigma_m:
            self.samples.clear()
        self.samples.append((stamp, now, value))
        values = np.array([v for _, _, v in self.samples])
        median = float(np.median(values))
        sigma = float(1.4826 * np.median(abs(values - median)))
        if (len(values) < c.baseline_min_samples
                or stamp - self.samples[0][0] < c.baseline_initialize_s
                or now - self.samples[0][1] < c.baseline_initialize_s
                or sigma > c.baseline_stable_sigma_m
                or float(np.max(abs(values - median))) > 3 * c.baseline_stable_sigma_m):
            return 'rtk_baseline_learning'
        self.reference_m, self.sigma_m = median, sigma
        self.samples.clear()
        return None

    def diagnostics(self):
        return dict(baseline_ready=self.reference_m is not None,
                    baseline_reference_m=self.reference_m,
                    baseline_sigma_m=self.sigma_m,
                    baseline_sample_count=len(self.samples))
