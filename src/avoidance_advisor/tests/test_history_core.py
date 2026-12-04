import math

import numpy as np
import pytest

from avoidance_advisor.history_core import PoseSample, align_scan, build_scan_history, pose_at, target_view_evidence, target_view_sequence


def test_static_point_is_aligned_after_robot_translation_and_turn():
    past = PoseSample(1., 0., 0., 0.)
    current = PoseSample(2., 3., 0., math.pi/2)
    assert np.allclose(align_scan(np.array([[5., 1.]]), past, current), [[1., -2.]])


def test_yaw_interpolation_crosses_pi_without_turning_through_zero():
    poses = [PoseSample(1., 0., 0., math.radians(179)), PoseSample(1.2, 0., 0., math.radians(-179))]
    assert abs(pose_at(poses, 1.1).yaw) == pytest.approx(math.pi)


def test_stale_or_missing_pose_never_claims_motion_compensation():
    assert pose_at([PoseSample(1., 0., 0., 0.)], 2.) is None
    png, lines, trace = build_scan_history([(2., np.array([[.5, 0.]]))], [], 2.)
    assert png is None and trace == []
    assert 'unavailable' in lines[0]


def test_static_returns_stay_at_same_distance_in_current_corridor():
    # 自車が1m前進しても、同じ世界座標の点は現在座標で0.5mに重なる。
    points = np.column_stack((np.full(8, 1.5), np.linspace(-.1,.1,8)))
    poses = [PoseSample(1., 0., 0., 0.), PoseSample(2., 1., 0., 0.)]
    png, lines, trace = build_scan_history([(1., points), (2., points-[1.,0.])], poses, 2.)
    assert png.startswith(b'\x89PNG')
    assert [row['front_x_p05_m'] for row in trace] == pytest.approx([.5,.5])


def test_approach_frame_requires_lidar_support_at_the_same_world_position():
    poses = [PoseSample(1.,0.,0.,0.),PoseSample(2.,1.7,0.,0.)]
    old = np.column_stack((np.full(10,2.2),np.linspace(-.05,.05,10)))
    current = old-[1.7,0.]
    evidence = target_view_evidence([(1.,old),(2.,current)],poses,2.,[1.,2.])
    assert evidence['stamp'] == 1.
    assert evidence['supporting_points'] == 10
    assert evidence['association'] == 'static_spatial_candidate_not_identity'
    assert target_view_evidence([(1.,old+[0.,1.]),(2.,current)],poses,2.,[1.,2.]) is None


def test_search_adds_earlier_supported_approach_view_and_rejects_unrelated_returns():
    poses = [PoseSample(0.,0.,0.,0.),PoseSample(2.,2.2,0.,0.),PoseSample(4.,3.9,0.,0.)]
    world = np.column_stack((np.full(10,4.4),np.linspace(-.05,.05,10)))
    scans = [(p.stamp,world-[p.x,p.y]) for p in poses]
    views = target_view_sequence(scans,poses,4.,[0.,2.,4.])
    assert [view['stamp'] for view in views] == [0.,2.]
    scans[0] = (0.,world+[0.,1.])
    assert [view['stamp'] for view in target_view_sequence(scans,poses,4.,[0.,2.,4.])] == [2.]


def test_search_does_not_use_future_or_expired_photos():
    poses = [PoseSample(0.,0.,0.,0.),PoseSample(40.,1.7,0.,0.)]
    points = np.column_stack((np.full(10,2.2),np.linspace(-.05,.05,10)))
    assert target_view_sequence([(0.,points),(40.,points-[1.7,0.])],poses,40.,[0.,41.]) == []
