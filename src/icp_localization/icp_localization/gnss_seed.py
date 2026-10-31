"""GNSS初期候補の品質判定。HDOPをメートル単位の誤差として扱わない。"""
import math
import numpy as np


def seed_rejection(fix, status, policy='receiver_covariance'):
    if status.rtk_state != 4 or fix.status.status < 0:
        return 'initial_gnss_requires_rtk_fix'
    if not (-90 <= fix.latitude <= 90 and -180 <= fix.longitude <= 180):
        return 'initial_gnss_invalid_coordinates'
    if not (0 <= status.heading_deg <= 360 and 0 < status.heading_stddev_deg <= 3.):
        return 'initial_gnss_heading_quality'
    if policy == 'fix_hdop':
        if not (status.num_satellites >= 20 and 0 < status.hdop <= 1.
                and 0 <= status.correction_age_s <= 1.5):
            return 'initial_gnss_fix_quality'
        return None
    if policy != 'receiver_covariance':
        raise ValueError('Unknown gnss_seed_quality policy')
    if fix.position_covariance_type == 0:
        return 'initial_gnss_covariance_unknown'
    cov = np.array(fix.position_covariance).reshape(3, 3)[:2, :2]
    if not np.isfinite(cov).all() or not np.allclose(cov, cov.T):
        return 'initial_gnss_invalid_covariance'
    eig = np.linalg.eigvalsh(cov)
    if eig[0] <= 0 or eig[-1] > .3**2:
        return 'initial_gnss_covariance_exceeds_limit'
    return None
