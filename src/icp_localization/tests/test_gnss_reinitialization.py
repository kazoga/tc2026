"""ROSグラフを作らず、初期位置待ちからFIXで再初期化する条件を確認する。"""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from geo_pose_converter.geo_core import ProjectionConfig
from icp_localization.node import Localizer
from icp_localization.tracker import Tracker


def waiting_localizer():
    tracker = Tracker()
    tracker.initialized_once = True
    tracker.clear('lio_discontinuity_wait_gnss_fix')
    seeds = []
    def seed(point):
        seeds.append(point.copy())
        result = np.eye(4)
        result[:2, 3] = point[:2]
        return result
    node = NS(core=tracker, initialize_from_gnss=True, pending_seed=None,
              pending_seed_deadline=0., gnss_seed_quality='fix_hdop',
              projection=ProjectionConfig(36., 140., 20.), heading_offset=180.,
              engine=NS(seed=seed), fixes={}, statuses={}, fresh=lambda msg: msg.fresh)
    fix = NS(status=NS(status=2), latitude=36.00001, longitude=140.00001, fresh=True)
    status = NS(rtk_state=4, heading_deg=270., heading_stddev_deg=1.,
                num_satellites=30, hdop=.6, correction_age_s=.5, fresh=True)
    node.fixes[100] = fix
    node.statuses[100] = status
    return node, fix, status, seeds


def test_fix_can_initialize_again_after_a_previously_successful_tracking_session():
    node, _, _, seeds = waiting_localizer()
    old_generation = node.core.generation
    Localizer.match_fix(node, 100)
    assert len(seeds) == 1 and node.pending_seed is not None
    # FIXの位置を使い、記録ルートの先頭座標には戻さない。
    assert .8 < seeds[0][0] < 1.0 and 1. < seeds[0][1] < 1.2
    assert seeds[0][2] == pytest.approx(0.)
    assert node.core.generation == old_generation
    assert node.core.pose is None and not node.core.localized
    assert node.core.state(0.) == 'WAIT_INITIAL_POSE'
    # LIOとの同期と地図照合が済むまでは、FIXだけで有効な姿勢にしない。


@pytest.mark.parametrize('state', ['tracking', 'prediction', 'matching', 'manual_seed', 'disabled'])
def test_fix_never_replaces_an_active_pose_or_manual_seed(state):
    node, _, _, seeds = waiting_localizer()
    if state == 'disabled':
        node.initialize_from_gnss = False
    elif state == 'manual_seed':
        node.pending_seed = np.eye(4)
        node.pending_seed_deadline = float('inf')
    else:
        node.core.pose = np.eye(4)
        node.core.localized = state != 'matching'
        node.core.reason = 'map_correction_rejected' if state == 'prediction' else 'icp_ok'
    Localizer.match_fix(node, 100)
    assert not seeds


@pytest.mark.parametrize('invalid', ['float', 'stale_fix', 'stale_status', 'heading', 'correction_age'])
def test_fix_recovery_keeps_freshness_and_heading_quality_checks(invalid):
    node, fix, status, seeds = waiting_localizer()
    if invalid == 'float':
        status.rtk_state = 3
    elif invalid == 'stale_fix':
        fix.fresh = False
    elif invalid == 'stale_status':
        status.fresh = False
    elif invalid == 'heading':
        status.heading_stddev_deg = 10.
    else:
        status.correction_age_s = 2.
    Localizer.match_fix(node, 100)
    assert not seeds and node.pending_seed is None


def test_fix_and_status_must_belong_to_the_same_measurement():
    node, _, status, seeds = waiting_localizer()
    node.statuses = {101: status}
    Localizer.match_fix(node, 100)
    Localizer.match_fix(node, 101)
    assert not seeds


@pytest.mark.parametrize('automatic', [True, False])
def test_lio_discontinuity_leads_to_the_configured_initialization_path(automatic):
    from nav_msgs.msg import Odometry
    node, _, _, seeds = waiting_localizer()
    node.initialize_from_gnss = automatic
    node.core.pose = np.eye(4)
    node.core.localized = True
    old = Odometry()
    old.header.stamp.sec = 10
    old.header.frame_id = 'camera_init'
    old.child_frame_id = 'body'
    old.pose.pose.orientation.w = 1.
    node.latest = (old, np.eye(4))
    node.odoms, node.clouds = {}, {}
    node.invalidate_lio = Localizer.invalidate_lio.__get__(node)
    node.trim = Localizer.trim
    node.submit = node.publish_pose = lambda: None
    new = Odometry()
    new.header.stamp.sec = 11
    new.header.frame_id = 'camera_init'
    new.child_frame_id = 'body'
    new.pose.pose.orientation.w = 1.
    # fresh()は受信判定の代役。この試験は時刻差による連続性喪失を対象にする。
    node.fresh = lambda msg: True
    Localizer.on_lio(node, new)
    assert node.core.pose is None and not node.core.localized
    assert node.core.reason == ('lio_discontinuity_wait_gnss_fix' if automatic
                                else 'lio_discontinuity_set_initialpose')
    Localizer.match_fix(node, 100)
    assert bool(seeds) == automatic
