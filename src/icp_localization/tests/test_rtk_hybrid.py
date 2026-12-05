"""RTK優先・非FIX時ICP補完のハイブリッド自己位置調停の単体テスト。"""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from geo_pose_converter.geo_core import ProjectionConfig
from icp_localization.node import Localizer, base_at_stamp
from icp_localization.rtk_hybrid import (
    RtkPrimaryArbitrator,
    RtkPrimaryConfig,
    rtk_quality_rejection,
    yaw_from_matrix,
)
from icp_localization.tracker import Tracker


def make_pose(x=0.0, y=0.0, z=0.5, yaw=0.0, roll=0.0, pitch=0.0):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', [roll, pitch, yaw]).as_matrix()
    t[:3, 3] = [x, y, z]
    return t


def make_rtk(rtk_state=4, sats=30, hdop=0.6, hdg=270.0, hdg_std=1.2, bsl=0.248, age=0.6, lat=36.0, lon=140.0):
    fix = NS(status=NS(status=2), latitude=lat, longitude=lon, fresh=True)
    status = NS(
        rtk_state=rtk_state,
        num_satellites=sats,
        hdop=hdop,
        heading_deg=hdg,
        heading_stddev_deg=hdg_std,
        baseline_length_m=bsl,
        correction_age_s=age,
        fresh=True,
    )
    return fix, status


def test_quality_gate_accepts_good_fix_and_rejects_degraded_inputs():
    cfg = RtkPrimaryConfig(enabled=True, baseline_tolerance_m=0.04)
    fix, st = make_rtk()
    assert rtk_quality_rejection(fix, st, cfg) is None

    for key, val, expected in [
        ('rtk_state', 3, 'rtk_not_fix'),
        ('num_satellites', 14, 'rtk_low_satellites'),
        ('hdop', 1.8, 'rtk_high_hdop'),
        ('correction_age_s', 2.5, 'rtk_stale_correction'),
        ('heading_stddev_deg', 4.5, 'rtk_heading_quality'),
        ('heading_stddev_deg', 0.0, 'rtk_heading_quality'),
        ('baseline_length_m', 0.05, 'rtk_baseline_invalid_length'),
        ('baseline_length_m', 3.7, 'rtk_baseline_invalid_length'),
    ]:
        f, s = make_rtk()
        setattr(s, key, val)
        assert rtk_quality_rejection(f, s, cfg) == expected


def test_recovery_hold_and_smooth_blending_eliminate_step_jumps():
    cfg = RtkPrimaryConfig(
        enabled=True,
        initial_hold_s=0.5,
        recovery_hold_s=2.0,
        blend_speed_mps=0.5,
        blend_yaw_rate_deg_s=20.0,
    )
    arb = RtkPrimaryArbitrator(cfg)
    icp = make_pose(x=10.0, y=0.0, z=1.2, yaw=0.0, roll=0.02, pitch=-0.01)

    # まずICPで出力を開始する
    pose, src = arb.select_pose(0.0, icp, 'ICP_TRACKING')
    assert src == 'ICP' and pose[0, 3] == pytest.approx(10.0)

    # RTKが良質になってもrecovery_hold_s(2.0s)未満では切り替わらない
    for k in range(20):
        t = 0.1 * (k + 1)
        arb.observe_rtk(t, t, np.array([10.30, 0.0]), math.radians(6.0), None)
        pose, src = arb.select_pose(t, icp, 'ICP_TRACKING')
        assert src == 'ICP'

    # 2.0s連続良質でRTKへ切り替わり、初回の段差はC0連続で吸収される
    t_sw = 2.1
    arb.observe_rtk(t_sw, t_sw, np.array([10.30, 0.0]), math.radians(6.0), None)
    pose_sw, src = arb.select_pose(t_sw, icp, 'ICP_TRACKING')
    assert src == 'RTK'
    # 0.1s刻みの移動量 <= blend_speed * dt = 0.05m
    assert abs(pose_sw[0, 3] - 10.0) <= 0.055
    # ZはICPの3D姿勢を引き継ぐ
    assert pose_sw[2, 3] == pytest.approx(1.2)

    # 1.0s経過後にはRTK目標へ完全収束している（定常遅延ゼロ）
    for k in range(1, 11):
        t = t_sw + 0.1 * k
        arb.observe_rtk(t, t, np.array([10.30, 0.0]), math.radians(6.0), None)
        pose, src = arb.select_pose(t, icp, 'ICP_TRACKING')
    assert src == 'RTK'
    assert pose[0, 3] == pytest.approx(10.30, abs=1e-4)
    assert math.degrees(yaw_from_matrix(pose[:3, :3])) == pytest.approx(6.0, abs=1e-3)
    assert arb.blend_offset_m == pytest.approx(0.0, abs=1e-6)

    # FIX喪失時は即座にICPへ戻り、戻るときも段差ジャンプしない
    t_lost = t + 0.1
    arb.observe_rtk(t_lost, t_lost, None, None, 'rtk_not_fix')
    pose_back, src = arb.select_pose(t_lost, icp, 'ICP_TRACKING')
    assert src == 'ICP'
    assert abs(pose_back[0, 3] - 10.30) <= 0.055


def test_spike_rejection_blocks_single_shot_position_and_heading_jumps():
    cfg = RtkPrimaryConfig(enabled=True, initial_hold_s=0.2, recovery_hold_s=1.0)
    arb = RtkPrimaryArbitrator(cfg)
    for k in range(5):
        t = 0.1 * k
        arb.observe_rtk(t, t, np.array([1.0, 2.0]), 0.0, None)
    assert arb.active

    # 180度方位飛び（E01付近の異常模擬）を即時棄却しICP側へ落とす
    arb.observe_rtk(0.5, 0.5, np.array([1.0, 2.0]), math.pi, None)
    assert not arb.active and arb.reason == 'rtk_jump_rejected'


def test_lio_interpolation_advances_rtk_pose_between_fixes():
    cfg = RtkPrimaryConfig(enabled=True, initial_hold_s=0.0)
    arb = RtkPrimaryArbitrator(cfg)
    lio0 = make_pose(x=0.0, y=0.0, z=0.0, yaw=0.0)
    lio1 = make_pose(x=0.05, y=0.0, z=0.0, yaw=0.0)
    arb.observe_rtk(1.0, 1.0, np.array([5.0, 1.0]), math.pi / 2.0, None, lio_base=lio0, lio_stamp_s=1.0)
    icp = make_pose(x=5.0, y=1.0, z=0.3, yaw=math.pi / 2.0)
    pose, src = arb.select_pose(1.05, icp, 'ICP_TRACKING', lio_base=lio1, lio_stamp_s=1.05)
    assert src == 'RTK'
    # yaw=pi/2(北向き)で体軸前進0.05mなのでYが+0.05m進む
    assert pose[0, 3] == pytest.approx(5.0, abs=1e-4)
    assert pose[1, 3] == pytest.approx(1.05, abs=1e-4)


def test_rtk_fallback_uses_anchor_when_icp_is_not_localized():
    cfg = RtkPrimaryConfig(enabled=True, initial_hold_s=0.0)
    arb = RtkPrimaryArbitrator(cfg)
    arb.observe_rtk(1.0, 1.0, np.array([2.0, 3.0]), 0.2, None)
    pose, src = arb.select_pose(
        1.0, None, 'WAIT_INITIAL_POSE',
        fallback_base_pose_fn=lambda xy, yaw: make_pose(xy[0], xy[1], 1.5, yaw),
    )
    assert src == 'RTK'
    assert pose[0, 3] == pytest.approx(2.0)
    assert pose[1, 3] == pytest.approx(3.0)
    assert pose[2, 3] == pytest.approx(1.5)


def test_gnss_antenna_offset_when_icp_is_localized_but_lio_is_unmatched():
    node = NS(core=NS(localized=True), engine=NS(antenna=np.array([.2, 0., .5])))
    base = Localizer._base_xy_from_gnss(node, np.array([4., 5.]), math.pi / 2, None)
    np.testing.assert_allclose(base, [4., 4.8])


@pytest.mark.parametrize('manual', [False, True])
def test_localizer_match_fix_retries_only_automatic_initialization(manual):
    tracker = Tracker()
    tracker.raw = np.eye(4)
    tracker.pose = np.eye(4)
    tracker.localized = False
    tracker.reason = 'map_correction_rejected'
    tracker.last_accepted = -10.0

    seeds = []
    def fake_seed(pt):
        seeds.append(pt.copy())
        m = np.eye(4)
        m[:2, 3] = pt[:2]
        return m

    cfg = RtkPrimaryConfig(
        enabled=True, initial_hold_s=0.0, recovery_hold_s=0.0,
        icp_reseed_timeout_s=0.01,
    )
    arb = RtkPrimaryArbitrator(cfg)
    import time
    now = time.monotonic()
    for i in range(25):
        arb.baseline.reject(now - 2.5 + i * .1, 7.5 + i * .1, .248)
    assert arb.baseline.reference_m == pytest.approx(.248)
    pub_calls = []
    node = NS(
        core=tracker,
        rtk_hybrid=arb,
        initialize_from_gnss=True,
        pending_seed=None,
        pending_seed_deadline=0.0,
        gnss_seed_quality='fix_hdop',
        projection=ProjectionConfig(36.0, 140.0, 20.0),
        heading_offset=180.0,
        engine=NS(base_imu=np.eye(4), seed=fake_seed, antenna=np.array([-0.044, 0.0, 0.564]), base_pose=lambda m: m),
        fixes={},
        statuses={},
        latest=None, manual_initialization=manual, odoms={},
        fresh=lambda msg: True,
        publish_pose=lambda: pub_calls.append(True),
    )
    node._base_xy_from_gnss = Localizer._base_xy_from_gnss.__get__(node)
    fix, st = make_rtk(lat=36.00001, lon=140.00001)
    fix.header = NS(stamp=NS(sec=10, nanosec=0))
    st.header = NS(stamp=NS(sec=10, nanosec=0))
    node.latest = (fix, np.eye(4))
    node.odoms[100] = node.latest
    node.fixes[100] = fix
    node.statuses[100] = st

    # 自動初期化の照合待ちが期限に達した場合だけ候補を再投入する。
    Localizer.match_fix(node, 100)
    assert arb.active and len(pub_calls) == 1
    if not manual:
        arb.icp_unconfirmed_since_mono -= 1.0
    fix2, st2 = make_rtk(lat=36.00001, lon=140.00001)
    fix2.header = NS(stamp=NS(sec=10, nanosec=100_000_000))
    st2.header = NS(stamp=NS(sec=10, nanosec=100_000_000))
    node.latest = (fix2, np.eye(4))
    node.odoms[101] = node.latest
    node.fixes[101] = fix2
    node.statuses[101] = st2
    Localizer.match_fix(node, 101)
    assert len(seeds) == (0 if manual else 1)
    assert (node.pending_seed is None) == manual


@pytest.mark.parametrize('recovering', [False, True])
def test_separated_fixes_do_not_satisfy_hold(recovering):
    arb = RtkPrimaryArbitrator()
    if recovering:
        arb.select_pose(0., make_pose(), 'ICP_TRACKING')
    hold = arb.config.recovery_hold_s if recovering else arb.config.initial_hold_s
    arb.observe_rtk(.1, .1, np.zeros(2), 0., None)
    for i in range(round(hold * 10)):
        t = 10 + i / 10
        assert not arb.observe_rtk(t, t, np.zeros(2), 0., None)
    assert arb.observe_rtk(10 + hold, 10 + hold, np.zeros(2), 0., None)


def test_delayed_fix_on_tilted_imu_and_freeze_before_fallback():
    mount = make_pose(-.011, .02, .414, pitch=math.radians(26.9))
    imu_base = np.linalg.inv(mount)
    engine = NS(base_pose=lambda raw: raw @ imu_base)
    def base(t):
        return make_pose(x=t, yaw=t / 2)
    history = {t: (None, base(t / 1000) @ mount) for t in (900, 1100)}
    anchor = base_at_stamp(history, 1000, engine)
    np.testing.assert_allclose(anchor, base(1.), atol=1e-12)
    assert base_at_stamp(history, 850, engine) is None
    arb = RtkPrimaryArbitrator(RtkPrimaryConfig(initial_hold_s=0.))
    arb.observe_rtk(1.1, 1., np.array([1., 0.]), .5, None, anchor, 1.)
    for t in (1.1, 1.29, 1.31, 1.59):
        pose, source = arb.select_pose(t, base(t), 'ICP_TRACKING', base(t), t)
        expected = min(t, 1.29)
        assert source == 'RTK'
        np.testing.assert_allclose(pose, base(expected), atol=1e-12)
    pose, source = arb.select_pose(1.61, base(1.61), 'ICP_TRACKING', base(1.61), 1.61)
    assert source == 'ICP' and 1.29 <= pose[0, 3] <= 1.301


def test_clock_rewind_clears_rtk_and_accepts_new_epoch():
    arb = RtkPrimaryArbitrator(RtkPrimaryConfig(enabled=True, initial_hold_s=.1))
    for t in (90., 90.2):
        arb.observe_rtk(t, t, np.ones(2), .1, None)
    arb.select_pose(90.2, make_pose(), 'ICP_TRACKING')
    node = NS(rtk_hybrid=arb, core=Tracker(), ros_now=lambda: 1., last_ros=90.2,
              odoms={1: True}, clouds={}, fixes={}, statuses={}, future=None,
              last_status=float('inf'), initialize_from_gnss=True)
    node.invalidate_lio = Localizer.invalidate_lio.__get__(node)
    Localizer.tick(node)
    assert node.latest is None and not node.odoms and node.rtk_hybrid.output_xy is None
    assert not node.rtk_hybrid.observe_rtk(91., 1., np.zeros(2), 0., None)
    assert node.rtk_hybrid.observe_rtk(91.2, 1.2, np.zeros(2), 0., None)


def test_localizer_node_rtk_primary_end_to_end_switch_and_fallback(tmp_path):
    """実Localizerノード＋small_gicpを別プロセス・LOCALHOST隔離で起動し、
    RTK優先(RTK_TRACKING)↔非FIX時ICPフォールバック(ICP_TRACKING)↔RTK復帰を結合検証する。"""
    import importlib.util
    import os
    import subprocess
    import sys

    if importlib.util.find_spec('small_gicp') is None:
        pytest.skip('small_gicp is not available in PYTHONPATH')

    script = r'''
import json
import math
import sys
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String
from rtk_gps_um982_msgs.msg import RtkStatus
from geo_pose_converter.geo_core import EnuPoint, ProjectionConfig, enu_to_llh
from icp_localization.node import Localizer
from icp_localization.registration import sha256
from rtk_gps_um982.driver_node import Um982DriverNode
from um982.types import PositionData
from types import SimpleNamespace

tmp_path = Path(sys.argv[1])
backend_path = sys.argv[2]
proj_dict = dict(origin_latitude=36., origin_longitude=140., origin_altitude=20.,
                 map_yaw_offset_rad=0., map_frame_id='map', datum='WGS84')
proj = ProjectionConfig(**proj_dict)

rng = np.random.default_rng(13)
xy = rng.uniform(-8, 8, (6000, 2))
ground = np.column_stack([xy, np.zeros(len(xy))])
walls = [
    np.column_stack([np.full(4000, 7.), rng.uniform(-8, 8, 4000), rng.uniform(0, 5, 4000)]),
    np.column_stack([rng.uniform(-8, 8, 4000), np.full(4000, 6.), rng.uniform(0, 5, 4000)]),
]
points = np.vstack([ground, *walls])
np.save(tmp_path / 'points.npy', points)
anchor = np.eye(4); anchor[2, 3] = 1.0
np.save(tmp_path / 'anchors.npy', anchor[None])
manifest = dict(
    schema=1, projection=proj_dict,
    points=dict(path='points.npy', sha256=sha256(tmp_path / 'points.npy')),
    base_anchors=dict(path='anchors.npy', sha256=sha256(tmp_path / 'anchors.npy')),
)
manifest_path = tmp_path / 'map.json'
manifest_path.write_text(json.dumps(manifest))

context = Context()
rclpy.init(context=context)
node = peer = executor = None
try:
    values = {
        **proj_dict,
        'map_manifest': str(manifest_path),
        'backend_python_path': backend_path,
        'base_imu_xyz': [0., 0., 0.],
        'base_imu_rpy_deg': [0., 0., 0.],
        'antenna_xyz': [-0.044, 0., 0.564],
        'gnss_heading_offset_deg': 180.0,
        'gnss_seed_quality': 'fix_hdop',
        'publish_base_tf': False,
        'rtk_primary.enabled': True,
        'rtk_primary.icp_reseed_timeout_s': 1.1,
        'rtk_primary.initial_hold_s': 0.2,
        'rtk_primary.recovery_hold_s': 0.5,
        'rtk_primary.blend_speed_mps': 0.5,
    }
    node = Localizer(context=context, parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
    peer = Node('rtk_hybrid_e2e_peer', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node); executor.add_node(peer)
    pubs = {
        'odom': peer.create_publisher(Odometry, '/lio/odometry_raw', 10),
        'wheel': peer.create_publisher(Odometry, '/ypspur_ros/odom', 10),
        'cloud': peer.create_publisher(PointCloud2, '/cloud_registered_body', 10),
        'fix': peer.create_publisher(NavSatFix, '/rtk_gps/fix', 10),
        'status': peer.create_publisher(RtkStatus, '/rtk_gps/rtk_status', 10),
    }
    driver = SimpleNamespace(_relay=None, _min_fix='standalone', _stamp_source='gnss_utc',
                             _transport_delay_ms=0, get_clock=peer.get_clock,
                             _frame_id='gps_link', _hdop_sigma=1., _pub_fix=pubs['fix'],
                             _pub_status=pubs['status'], _pub_imu=None,
                             _client=SimpleNamespace(get_rtcm_bytes=lambda: 0))
    poses, statuses = [], []
    peer.create_subscription(PoseWithCovarianceStamped, '/localization/pose_enu', poses.append, 10)
    peer.create_subscription(String, '/localization/icp_status', lambda m: statuses.append(json.loads(m.data)), 10)
    noise = np.random.default_rng(7)

    def spin(duration, *, icp_x=0.0, rtk_x=0.0, rtk_state=4, hdg_std=1.2, bsl=0.43, bad_cloud=False, motion_start=None, fix_delay=0., heading_stamp=None, lio=True, wheel_speed=None, until=None):
        end = time.monotonic() + duration
        next_send = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                next_send = time.monotonic() + 0.05
                h = Header(); h.stamp = peer.get_clock().now().to_msg(); h.frame_id = 'body'
                ros_s = h.stamp.sec + h.stamp.nanosec * 1e-9
                heading = 0.
                if motion_start is not None:
                    icp_x = .6 * (ros_s - motion_start)
                    heading = .2 * (ros_s - motion_start)
                m = Odometry(); m.header.stamp = h.stamp; m.header.frame_id = 'camera_init'
                m.child_frame_id = 'body'; m.pose.pose.orientation.w = math.cos(heading/2); m.pose.pose.position.x = icp_x
                m.pose.pose.orientation.z = math.sin(heading/2)
                if lio:
                    pubs['odom'].publish(m)
                p = np.ones((300, 3)) * 30.0 if bad_cloud else (points - [icp_x, 0.0, 1.0] + noise.normal(0.0, 0.001, points.shape))
                if heading:
                    c, sn = math.cos(heading), math.sin(heading)
                    p = p @ np.array([[c,-sn,0.],[sn,c,0.],[0.,0.,1.]])
                if lio:
                    pubs['cloud'].publish(create_cloud_xyz32(h, p.astype(np.float32)))
                if wheel_speed is not None:
                    wheel = Odometry()
                    wheel.header.stamp = h.stamp
                    wheel.child_frame_id = 'base_link'
                    wheel.twist.twist.linear.x = wheel_speed
                    pubs['wheel'].publish(wheel)
                if rtk_state is not None:
                    # antenna is at rtk_x - 0.044 for yaw=0
                    fix_heading = heading
                    if motion_start is not None:
                        rtk_x = icp_x - .6 * fix_delay
                        fix_heading -= .2 * fix_delay
                    llh = enu_to_llh(EnuPoint(rtk_x - .044 * math.cos(fix_heading),
                                               -.044 * math.sin(fix_heading), 0.), proj)
                    fix_time = ros_s - fix_delay
                    pos = PositionData(lat=llh.latitude, lon=llh.longitude, alt=20.,
                        heading=270. - math.degrees(fix_heading), pitch=0., speed_knots=None,
                        course=None, rtk_state='rtk_fix' if rtk_state == 4 else 'rtk_float',
                        num_sats=36, hdop=.5, baseline_m=bsl, timestamp=fix_time,
                        diff_age=.5, heading_stddev=hdg_std, pitch_stddev=1.,
                        heading_timestamp=heading_stamp if heading_stamp is not None else fix_time)
                    Um982DriverNode._on_position(driver, pos)
            executor.spin_once(timeout_sec=0.005)
            if until is not None and until():
                return
        if until is not None:
            raise AssertionError(f'Condition not met: last_status={statuses[-1] if statuses else None}')

    spin(3., bad_cloud=True, until=lambda: node.core.state(time.monotonic()) == 'INITIALIZING')
    generation = node.core.generation
    spin(3., bad_cloud=True, until=lambda: node.core.generation > generation)
    # 1) 良質RTKでRTK_TRACKINGへ入り、裏のICPも同時に確立する
    spin(3.0, icp_x=0.0, rtk_x=0.20, until=lambda: (
        node.core.localized and statuses and statuses[-1].get('state') == 'RTK_TRACKING'
        and statuses[-1].get('icp_state') == 'ICP_TRACKING'
        and len(poses) > 3 and abs(poses[-1].pose.pose.position.x - 0.20) < 0.05
    ))
    assert statuses[-1]['baseline_ready'] is True
    assert abs(statuses[-1]['baseline_reference_m'] - .43) < 1e-6
    assert statuses[-1]['pose_source'] == 'RTK'
    assert statuses[-1]['icp_state'] == 'ICP_TRACKING'

    # 位置FIXが続いても、方位文だけが途絶するとICPへ切り替わる。
    frozen = peer.get_clock().now().nanoseconds * 1e-9
    spin(2., rtk_x=.20, heading_stamp=frozen, until=lambda: (
        statuses[-1]['state'] == 'ICP_TRACKING' and statuses[-1]['rtk_reason'] == 'rtk_heading_quality'))
    spin(2., rtk_x=.20, until=lambda: statuses[-1]['state'] == 'RTK_TRACKING'
         and abs(poses[-1].pose.pose.position.x - .20) < .05)

    # 2) ICP点群が劣化(bad_cloud)してもRTK良質ならRTK_TRACKINGを維持して位置が飛ばない
    spin(0.8, icp_x=0.0, rtk_x=0.20, bad_cloud=True)
    assert statuses[-1]['state'] == 'RTK_TRACKING'
    assert abs(poses[-1].pose.pose.position.x - 0.20) < 0.05

    # ICP復旧を確認
    spin(2.0, icp_x=0.0, rtk_x=0.20, bad_cloud=False, until=lambda: statuses[-1].get('icp_state') == 'ICP_TRACKING')

    # 3) RTKが非FIX(FLOAT)になると即座にICP_TRACKINGへフォールバックし、0.0mへ滑らかに収束
    p_before = len(poses)
    spin(1.2, icp_x=0.0, rtk_x=0.20, rtk_state=3, until=lambda: (
        statuses[-1].get('state') == 'ICP_TRACKING' and abs(poses[-1].pose.pose.position.x - 0.0) < 0.05
    ))
    # ステップ不連続がないこと（0.05s刻みで最大0.15m未満）
    xs = [p.pose.pose.position.x for p in poses[p_before - 1:]]
    assert max(abs(b - a) for a, b in zip(xs, xs[1:])) < 0.15

    # 4) 方位異常(hdg_std=170deg)やベースライン異常(bsl=3.7m)のFIXは弾き、ICPを維持する
    spin(0.8, icp_x=0.0, rtk_x=2.0, rtk_state=4, hdg_std=170.0, bsl=3.7)
    assert statuses[-1]['state'] == 'ICP_TRACKING'
    assert abs(poses[-1].pose.pose.position.x - 0.0) < 0.06

    spin(.8, rtk_x=.20, bsl=.55)
    assert statuses[-1]['state'] == 'ICP_TRACKING'
    assert statuses[-1]['rtk_reason'] == 'rtk_baseline_out_of_range'
    assert abs(statuses[-1]['baseline_reference_m'] - .43) < 1e-6

    # 5) 良質FIXへ戻るとrecovery_hold_s(0.5s)後にRTK_TRACKINGへ滑らかに復帰
    spin(2.0, icp_x=0.0, rtk_x=0.18, rtk_state=4, hdg_std=1.2, bsl=0.43, until=lambda: (
        statuses[-1].get('state') == 'RTK_TRACKING' and abs(poses[-1].pose.pose.position.x - 0.18) < 0.05
    ))
    start = peer.get_clock().now().nanoseconds * 1e-9
    spin(1.4, motion_start=start, fix_delay=.15)
    def pose_time(p):
        return p.header.stamp.sec + p.header.stamp.nanosec * 1e-9
    assert statuses[-1]['state'] == 'RTK_TRACKING'
    assert abs(poses[-1].pose.pose.position.x - .6 * (pose_time(poses[-1]) - start)) < .035
    first = len(poses) - 1
    spin(.9, motion_start=start, rtk_state=None)
    assert statuses[-1]['state'] == 'ICP_TRACKING'
    xs = [p.pose.pose.position.x for p in poses[first:]]
    assert len(xs) > 8 and min(np.diff(xs)) > -.015
    yaws = [2 * math.atan2(p.pose.pose.orientation.z, p.pose.pose.orientation.w) for p in poses[first:]]
    assert min(np.diff(yaws)) > -.01
    # 品質が成立したRTKはLIOなしで出力し、車輪の補間も短時間に限る。
    node.invalidate_lio('lio_discontinuity_wait_gnss_fix', reset_rtk=False)
    spin(3., lio=False, rtk_x=.22, until=lambda: (
        statuses[-1]['state'] == 'RTK_TRACKING' and abs(poses[-1].pose.pose.position.x - .22) < .05))
    first = len(poses)
    spin(.6, lio=False, rtk_x=.22, fix_delay=.05, wheel_speed=1.)
    assert statuses[-1]['state'] == 'RTK_TRACKING' and len(poses) > first
    assert node.wheel_twist is not None
    assert any(.25 < p.pose.pose.position.x < .38 for p in poses[first:])
    spin(.8, lio=False, rtk_state=None, wheel_speed=1.)
    assert statuses[-1]['state'] == 'NO_LIO' and not statuses[-1]['has_pose']
    first = len(poses)
    spin(.4, lio=False, rtk_x=.22, hdg_std=170., wheel_speed=1.)
    assert len(poses) == first
    print('E2E_OK')
finally:
    if executor:
        executor.shutdown()
    if node:
        node.destroy_node()
    if peer:
        peer.destroy_node()
    context.shutdown()
'''
    env = dict(os.environ)
    env.setdefault('ROS_DOMAIN_ID', '193')
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    proc = subprocess.run(
        [sys.executable, '-c', script, str(tmp_path), ''],
        env=env, capture_output=True, text=True, timeout=30,
    )
    assert proc.returncode == 0, f'stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}'
    assert 'E2E_OK' in proc.stdout
