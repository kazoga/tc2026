"""評価器の世代・鮮度・開始条件を、ROS contextを生成せず検証する."""

import importlib.util
import io
import json
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def evaluator(monkeypatch):
    pytest.importorskip('rclpy')
    pytest.importorskip('ros_gz_interfaces.msg')
    pytest.importorskip('tc_route_msgs.msg')
    tools = Path(__file__).resolve().parents[1]/'tools'
    monkeypatch.syspath_prepend(str(tools))
    spec = importlib.util.spec_from_file_location('terrain_evaluation_test',
                                                 tools/'evaluate_terrain_trial.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def monitor(evaluator, monkeypatch):
    node = object.__new__(evaluator.Monitor)
    node.started = 90.
    node.session_mode = True
    node.localization_mode = 'gnss'
    node.received = {}
    node.received_counts = {}
    node.issued = {}
    node.route = node.follower = node.navigation = None
    node.finished = node.finished_sim = None
    node.transitions = dict(route=[], follower=[], navigation=[], manager=[], avoidance=[],
                            sensor_health=[], icp_status=[])
    node.transition_keys = {}
    node.progress = {}
    node.samples = []
    node.states = []
    node.stop_samples = [(t, True) for t in [8.1, 8.5, 9., 9.5, 10.]]
    node.contact_messages = 0
    node.icp_status = None
    node.icp_state_counts = {}
    node.icp_state_wall_s = {}
    node.icp_last_observation = None
    node.icp_previous_correction_age = None
    node.icp_observed_correction_updates = 0
    node.icp_max_correction_age_s = None
    node.initial_pose_sent_ros_s = None
    node.telemetry = io.StringIO()
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=20_000_000_000))
    node.count_publishers = lambda topic: 1
    monkeypatch.setattr(evaluator.time, 'monotonic', lambda: 100.)
    from tc_route_msgs.msg import Route, Waypoint, FollowerState, NavigationStatus
    route = Route(version=7, waypoints=[Waypoint(label='end')])
    node.on_route(route)
    for key in node.input_health()['required'] + node.input_health()['monitored_sensors']:
        node.received[key] = 100.
        node.received_counts[key] = 1
        node.issued[key] = 20.
    node.follower = FollowerState(route_version=7, state='IDLE', target_valid=False)
    node.navigation = NavigationStatus(state='waiting_input', reason='follower_idle')
    return node


def test_finish_requires_current_route_endpoint_and_preserves_replay(monitor):
    from tc_route_msgs.msg import FollowerState, Route
    state = FollowerState(route_version=7, state='FINISHED', active_waypoint_index=0,
                          active_waypoint_label='end')
    state.header.stamp.sec = 20
    monitor.on_state(state)
    assert monitor.terminal_matches_route()
    assert monitor.finished == 100.
    monitor.on_route(monitor.route)
    assert monitor.finished == 100.
    state.route_version = 6
    assert not monitor.terminal_matches_route()
    state.route_version = 7
    state.active_waypoint_label = 'different'
    assert not monitor.terminal_matches_route()
    state.active_waypoint_label = 'end'
    state.active_waypoint_index = 1
    assert not monitor.terminal_matches_route()
    monitor.on_route(Route(version=8))
    assert monitor.finished is None


@pytest.mark.parametrize('source', ['receipt', 'stamp', 'future_stamp'])
def test_stale_odometry_never_proves_stopped(monitor, source):
    assert monitor.stopped()
    if source == 'receipt':
        monitor.received['odom'] = 97.
    else:
        monitor.issued['odom'] = 17. if source == 'stamp' else 21.
    assert not monitor.stopped()


def test_stop_window_requires_duration_and_continuous_fresh_zero(monitor):
    assert monitor.stopped()
    monitor.stop_samples[-2] = (9.5, False)
    assert not monitor.stopped()
    monitor.stop_samples = [(9.+i*.1, True) for i in range(10)]
    assert not monitor.stopped()


@pytest.mark.parametrize('fault', ['manual_resume_required', 'input_stale', 'ERROR',
                                  'lio_raw', 'route_version', 'contact_bridge'])
def test_initial_start_never_recovers_fault_or_missing_input(monitor, fault):
    assert monitor.ready_to_start()
    if fault == 'manual_resume_required':
        monitor.navigation.reason = fault
    elif fault == 'input_stale':
        monitor.navigation.state = fault
    elif fault == 'ERROR':
        monitor.follower.state = fault
    elif fault == 'lio_raw':
        monitor.received['lio_raw'] = 97.
    elif fault == 'route_version':
        monitor.follower.route_version = 6
    else:
        monitor.count_publishers = lambda topic: 0
    assert not monitor.ready_to_start()


def test_terrain_wall_clock_does_not_compare_sim_sensor_stamp(monitor):
    monitor.session_mode = False
    monitor.issued['odom'] = 1.
    assert monitor.fresh('odom')


def test_prepare_only_never_initializes_ros_or_starts_process(evaluator, monkeypatch, capsys):
    monkeypatch.setattr(evaluator, 'prepare_session_evaluation',
                        lambda args: ({}, {}, {'mode': 'session'}))
    def forbidden(*args, **kwargs):
        raise AssertionError('prepare-only must not start ROS or processes')
    monkeypatch.setattr(evaluator.rclpy, 'init', forbidden)
    monkeypatch.setattr(evaluator.subprocess, 'Popen', forbidden)
    assert evaluator.evaluate_session(SimpleNamespace(prepare_only=True)) == 0
    assert 'session' in capsys.readouterr().out


def test_group_shutdown_escalates_and_reaps(evaluator, monkeypatch):
    clock, alive, signals, waits = [0.], [True], [], []
    process = SimpleNamespace(pid=123, poll=lambda: None,
                              wait=lambda timeout: waits.append(timeout))
    def killpg(pid, sig):
        assert pid == 123
        if not alive[0]:
            raise ProcessLookupError()
        if sig:
            signals.append(sig)
            if sig == evaluator.signal.SIGKILL:
                alive[0] = False
    monkeypatch.setattr(evaluator.os, 'killpg', killpg)
    monkeypatch.setattr(evaluator.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(evaluator.time, 'sleep',
                        lambda value: clock.__setitem__(0, clock[0]+value))
    evaluator.stop_process(process)
    assert signals == [evaluator.signal.SIGINT, evaluator.signal.SIGTERM,
                       evaluator.signal.SIGKILL]
    assert waits and clock[0] < 15.


def test_session_scoring_failure_still_reaps_process(evaluator, monkeypatch, tmp_path):
    import json
    from unittest.mock import Mock
    plan = dict(output=str(tmp_path), domain_id=86, command=['simulated-launch'])
    monkeypatch.setattr(evaluator, 'prepare_session_evaluation',
                        lambda args: ({}, {}, plan))
    monitor = Mock(started=0., follower=None, navigation=None, lio_samples=[],
                   raw_lio_samples=[], blocked_scan=None)
    monitor.result.side_effect = RuntimeError('scoring failed')
    process = Mock(returncode=1)
    process.poll.return_value = 1
    monkeypatch.setattr(evaluator, 'Monitor', lambda *a, **k: monitor)
    monkeypatch.setattr(evaluator.rclpy, 'init', lambda: None)
    monkeypatch.setattr(evaluator.rclpy, 'spin_once', lambda *a, **k: None)
    monkeypatch.setattr(evaluator.rclpy, 'try_shutdown', lambda: None)
    monkeypatch.setattr(evaluator.subprocess, 'Popen', lambda *a, **k: process)
    monkeypatch.setattr(evaluator.time, 'monotonic', lambda: 1.)
    reaped = []
    monkeypatch.setattr(evaluator, 'stop_process', lambda p: reaped.append(p))
    assert evaluator.evaluate_session(SimpleNamespace(
        prepare_only=False, output=tmp_path, timeout=10., startup_timeout=5.)) == 1
    assert reaped == [process]
    result = json.loads((tmp_path/'result.json').read_text())
    assert result['processes_reaped']
    assert not result['goal_pass']
    assert result['scoring_error'] == 'RuntimeError: scoring failed'
    monitor.destroy_node.assert_called_once()


@pytest.mark.parametrize('condition', ['ready', 'signal', 'error', 'stale_odom',
                                      'still_moving', 'route_mismatch', 'recovery'])
def test_planned_stop_ack_requires_safe_line_stop(monitor, condition):
    monitor.route.waypoints[0].line_stop = True
    monitor.follower.state = 'WAITING_STOP'
    monitor.follower.active_waypoint_index = 0
    if condition == 'signal':
        monitor.route.waypoints[0].signal_stop = True
    elif condition == 'error':
        monitor.follower.state = 'ERROR'
    elif condition == 'stale_odom':
        monitor.received['odom'] = 97.
    elif condition == 'still_moving':
        monitor.stop_samples[-1] = (10., False)
    elif condition == 'route_mismatch':
        monitor.follower.route_version = 6
    elif condition == 'recovery':
        monitor.navigation.reason = 'manual_resume_required'
    assert monitor.planned_stop_ready() is (condition == 'ready')


def test_lio_dropout_is_diagnostic_when_fused_pose_continues(monitor):
    monitor.received['lio'] = 97.
    health = monitor.input_health()
    assert health['stale'] == []
    assert health['sensor_stale'] == ['lio']
    assert not monitor.ready_to_start()
    monitor.received['localization'] = 97.
    assert monitor.input_health()['stale'] == ['localization']


@pytest.mark.parametrize('kind,topic,payload', [
    ('alignment_status', '/lio/alignment_status',
     {'ready': False, 'reason': '静止確認中', 'rotation': None}),
    ('gnss_profile_status', '/sim/gnss_profile_status',
     {'availability': 'observed', 'rtk_state': 4}),
    ('gnss_profile_status', '/sim/gnss_profile_status', {'availability': 'gap'}),
    ('gnss_profile_status', '/sim/gnss_profile_status', {'availability': 'unknown'}),
])
def test_json_diagnostics_keep_payload_and_both_clocks(monitor, kind, topic, payload):
    from std_msgs.msg import String
    before = monitor.input_health()
    monitor.on_json_diagnostic(String(data=json.dumps(payload)), kind, topic)
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert entry == dict(kind=kind, wall_s=10., ros_s=20., sim_s=20.,
                         topic=topic, payload=payload)
    assert monitor.received_counts[kind] == 1
    after = monitor.input_health()
    assert after['required'] == before['required']
    assert after['monitored_sensors'] == before['monitored_sensors']
    assert after['stale'] == before['stale']
    assert monitor.ready_to_start()


@pytest.mark.parametrize('raw', ['{"ready":', '', '['*1100])
def test_invalid_diagnostic_json_is_recorded_without_stopping(monitor, raw):
    from std_msgs.msg import String
    monitor.on_json_diagnostic(String(data=raw), 'alignment_status', '/lio/alignment_status')
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert entry['payload'] is None
    assert entry['raw'] == raw
    assert entry['parse_error']
    assert monitor.ready_to_start()


def test_fusion_wait_state_is_recorded_without_pose_output(monitor):
    from tc_geo_msgs.msg import FusionState
    message = FusionState(mode='WAIT_GRAVITY_ALIGNMENT', has_estimate=False,
                          reason='静止して水平基準の確定を待ってください', estimate_stamp_s=19.5)
    message.header.stamp.sec = 20
    monitor.on_fusion_status(message)
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert entry['kind'] == 'fusion_status'
    assert entry['topic'] == '/fusion/status'
    assert (entry['wall_s'], entry['sim_s']) == (10., 20.)
    assert entry['payload']['mode'] == 'WAIT_GRAVITY_ALIGNMENT'
    assert entry['payload']['has_estimate'] is False
    assert entry['payload']['estimate_stamp_s'] == 19.5
    assert entry['payload']['header']['stamp']['sec'] == 20
    assert entry['payload']['reason'] == message.reason


def test_terrain_diagnostic_sim_stamp_comes_from_truth(monitor):
    from std_msgs.msg import String
    monitor.session_mode = False
    monitor.samples = [(9., 4.5)]
    monitor.on_json_diagnostic(String(data='{}'), 'alignment_status', '/lio/alignment_status')
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert entry['sim_s'] == 4.5
    assert entry['ros_s'] == 20.


def test_contact_records_collision_names_position_and_simulation_stamp(monitor):
    from geometry_msgs.msg import Vector3
    from ros_gz_interfaces.msg import Contact, Contacts, Entity
    monitor.contact_events = 0
    message = Contacts(contacts=[Contact(
        collision1=Entity(name='icart_mini::gnss_slave::collision'),
        collision2=Entity(name='observed_obstacles::link::collision'),
        positions=[Vector3(x=-9.7, y=-7.4, z=.6)], depths=[.00175])])
    message.header.stamp.nanosec = 1_000_000
    monitor.on_contacts(message)
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert monitor.contact_events == 1 and entry['contact_samples'] == 1
    assert entry['payload']['header']['stamp']['nanosec'] == 1_000_000
    contact = entry['payload']['contacts'][0]
    assert contact['collision1']['name'] == 'icart_mini::gnss_slave::collision'
    assert contact['collision2']['name'] == 'observed_obstacles::link::collision'
    assert contact['positions'][0] == dict(x=-9.7, y=-7.4, z=.6)
    assert contact['depths'] == [.00175]


@pytest.mark.parametrize('state,has_pose,can_start', [
    ('WAIT_INITIAL_POSE', False, False), ('INITIALIZING', False, False),
    ('NO_LIO', False, False), ('ICP_TRACKING', True, True),
    ('LIO_PREDICTION', True, True), ('ICP_TRACKING', False, False),
])
def test_icp_start_requires_localized_diagnostic_not_fusion(monitor, state, has_pose, can_start):
    from std_msgs.msg import String
    monitor.localization_mode = 'icp'
    for key in ['lio', 'rtk', 'fusion_status', 'alignment_status']:
        monitor.received.pop(key, None)
    monitor.on_icp_status(String(data=json.dumps(dict(
        state=state, has_pose=has_pose, map_correction_age_s=.2 if has_pose else None))))
    health = monitor.input_health()
    assert health['stale'] == health['sensor_stale'] == []
    assert set(health['monitored_sensors']) == {'points', 'lio_raw', 'imu'}
    assert monitor.ready_to_start() is can_start
    if can_start:
        monitor.received['icp_status'] = 97.
        assert not monitor.ready_to_start()
        assert monitor.input_health()['stale'] == ['icp_status']


@pytest.mark.parametrize('raw', ['{"state":', 'null', '[]',
                               '{"state":"ICP_TRACKING","has_pose":"false"}',
                               '{"state":"UNKNOWN","has_pose":true}'])
@pytest.mark.parametrize('previous_valid', [False, True])
def test_malformed_icp_diagnostic_cannot_authorize_initial_start(monitor, raw, previous_valid):
    from std_msgs.msg import String
    monitor.localization_mode = 'icp'
    if previous_valid:
        monitor.on_icp_status(String(data='{"state":"ICP_TRACKING","has_pose":true}'))
        assert monitor.ready_to_start()
    monitor.on_icp_status(String(data=raw))
    assert monitor.icp_status is None
    assert not monitor.ready_to_start()
    assert monitor.input_health()['stale'] == ['icp_status']
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert entry['kind'] == 'icp_status'
    assert entry.get('schema_error') or entry.get('parse_error')


def test_icp_diagnostics_record_prediction_time_and_observed_corrections(monitor, evaluator,
                                                                        monkeypatch):
    from std_msgs.msg import String
    clock = [100.]
    monkeypatch.setattr(evaluator.time, 'monotonic', lambda: clock[0])
    for now, state, age in [(100., 'ICP_TRACKING', .1), (100.2, 'ICP_TRACKING', .3),
                            (100.4, 'LIO_PREDICTION', .5), (100.6, 'ICP_TRACKING', .1)]:
        clock[0] = now
        monitor.on_icp_status(String(data=json.dumps(dict(
            state=state, has_pose=True, map_correction_age_s=age,
            reason='test', estimate_stamp_s=20., metrics={'overlap': .8}))))
    clock[0] = 100.8
    summary = monitor.icp_summary()
    assert summary['state_message_counts'] == {'ICP_TRACKING': 3, 'LIO_PREDICTION': 1}
    assert summary['state_observed_wall_s'] == pytest.approx(
        {'ICP_TRACKING': .6, 'LIO_PREDICTION': .2})
    assert summary['state_observed_wall_fraction'] == pytest.approx(
        {'ICP_TRACKING': .75, 'LIO_PREDICTION': .25})
    assert summary['max_map_correction_age_s'] == .5
    assert summary['observed_correction_updates'] == 2
    assert len(monitor.transitions['icp_status']) == 3
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert entry['payload']['metrics'] == {'overlap': .8}
    assert entry['wall_s'] == pytest.approx(10.6)
    assert entry['sim_s'] == entry['ros_s'] == 20.
    clock[0] = 200.
    assert sum(monitor.icp_summary()['state_observed_wall_s'].values()) == pytest.approx(2.6)


def test_localization_records_message_stamp_and_pose_without_truth_synchronization(monitor):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    monitor.gnss = True
    monitor.gnss_count = 0
    monitor.localization_errors = []
    monitor.pose = (3., 4.)
    message = PoseWithCovarianceStamped()
    message.header.frame_id = 'map'
    message.header.stamp.sec = 19
    message.header.stamp.nanosec = 500_000_000
    message.pose.pose.position.x = 3.
    message.pose.pose.position.y = 5.
    message.pose.pose.position.z = .7
    message.pose.pose.orientation.z = message.pose.pose.orientation.w = 2**-.5
    monitor.on_localization(message)
    entry = json.loads(monitor.telemetry.getvalue().splitlines()[-1])
    assert entry['stamp'] == 19.5 and entry['ros_s'] == 20.
    assert (entry['x'], entry['y'], entry['z']) == (3., 5., .7)
    assert entry['yaw'] == pytest.approx(1.57079632679)
    assert monitor.localization_errors == [1.]


def test_initial_pose_is_sent_once_after_receiver_and_sensor_readiness(monitor, evaluator):
    from builtin_interfaces.msg import Time
    from std_msgs.msg import String
    from unittest.mock import Mock
    monitor.localization_mode = 'icp'
    monitor.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=20_000_000_000, to_msg=lambda: Time(sec=20)))
    publisher = Mock()
    publisher.get_subscription_count.return_value = 0
    values = [1., 2., .3, 10., -20., 90.]
    monitor.on_icp_status(String(data='{"state":"WAIT_INITIAL_POSE","has_pose":false}'))
    assert not evaluator.publish_initial_pose_once(monitor, publisher, values, 'map')
    publisher.get_subscription_count.return_value = 1
    monitor.received['lio_raw'] = 97.
    assert not evaluator.publish_initial_pose_once(monitor, publisher, values, 'map')
    monitor.received['lio_raw'] = 100.
    assert evaluator.publish_initial_pose_once(monitor, publisher, values, 'map')
    assert not evaluator.publish_initial_pose_once(monitor, publisher, values, 'map')
    publisher.publish.assert_called_once()
    message = publisher.publish.call_args.args[0]
    assert message.header.frame_id == 'map' and message.header.stamp.sec == 20
    assert message.pose.pose.position.x == 1.
    q = message.pose.pose.orientation
    from scipy.spatial.transform import Rotation
    assert Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz', degrees=True) == (
        pytest.approx([10., -20., 90.]))
    assert not monitor.ready_to_start()
    monitor.on_icp_status(String(data='{"state":"ICP_TRACKING","has_pose":true}'))
    assert not monitor.ready_to_start()
    monitor.issued['localization'] = 20.01
    assert monitor.ready_to_start()
    entries = [json.loads(line) for line in monitor.telemetry.getvalue().splitlines()]
    assert len([entry for entry in entries if entry['kind'] == 'initial_pose']) == 1


@pytest.mark.parametrize('mode,initial_pose,expected_error', [
    ('icp', None, None), ('gnss', None, None),
    ('icp', [1., 2., 3., 4., 5., 6.], None),
    ('gnss', [0.]*6, 'localization_mode=icp'), ('icp', [float('nan')]*6, '有限'),
    ('icp', [0.]*5, '有限'),
])
def test_session_plan_keeps_localization_mode_and_initialization(evaluator, monkeypatch, tmp_path,
                                                               mode, initial_pose, expected_error):
    import geo_pose_converter.geo_core as geo
    import icart_bringup.localization_config as localization
    import icart_bringup.session_core as sessions
    trial = tmp_path/'trial'
    trial.mkdir()
    (trial/'trial.json').write_text(json.dumps(dict(points=[[0., 0.]], goal=[1., 0.])))
    data = dict(localization_mode=mode, trial_directory=str(trial), projection_params='projection')
    monkeypatch.setattr(sessions, 'load_session', lambda *args: data)
    monkeypatch.setattr(localization, 'localization_settings', lambda data: (data['localization_mode'], {}))
    monkeypatch.setattr(geo, 'load_projection_config_from_yaml',
                        lambda path: SimpleNamespace(map_frame_id='test_map'))
    dds = dict(rmw_implementation='test_rmw', fastrtps_default_profiles_file={'status': 'unset'})
    monkeypatch.setattr(evaluator, 'dds_execution_conditions', lambda: dds)
    args = SimpleNamespace(session=tmp_path/'session.yaml', output=tmp_path/'run', domain_id=None,
        startup_timeout=60., timeout=90., stagnation_timeout=90., ack_planned_stops=False,
        initial_pose=initial_pose)
    if expected_error:
        with pytest.raises(ValueError, match=expected_error):
            evaluator.prepare_session_evaluation(args)
        assert not args.output.exists()
        return
    _, _, plan = evaluator.prepare_session_evaluation(args)
    assert plan['localization_mode'] == mode
    assert plan['dds'] == dds
    assert 'localization_mode:='+mode in plan['command']
    assert 'use_ai_advice:=false' in plan['command']
    initialization = plan['localization_initialization']
    assert initialization['continuous_truth_pose_input'] is False
    if initial_pose is not None:
        assert initialization['source'] == 'explicit_initial_pose_once'
        assert initialization['explicit_pose_xyz_rpy_deg'] == initial_pose
        assert initialization['frame_id'] == 'test_map'
    elif mode == 'icp':
        assert initialization['source'] == 'gnss_seed'


def test_icp_monitor_has_no_truth_pose_publisher(evaluator, monkeypatch, tmp_path):
    subscriptions, publishers = [], []
    monkeypatch.setattr(evaluator.Node, '__init__', lambda *args, **kwargs: None)
    monkeypatch.setattr(evaluator.Monitor, 'create_subscription',
                        lambda self, kind, topic, *args: subscriptions.append(topic))
    monkeypatch.setattr(evaluator.Monitor, 'create_publisher',
                        lambda self, kind, topic, *args: publishers.append(topic))
    node = evaluator.Monitor({}, tmp_path, 0., session_mode=True, localization_mode='icp')
    assert node.publisher is None
    assert '/localization/pose_enu' not in publishers
    assert '/initialpose' not in publishers
    assert '/localization/icp_status' in subscriptions
    assert node.localization_mode == 'icp'
    node.telemetry.close()
    node.stream.close()


@pytest.mark.parametrize('environment_value', [None, ''])
def test_dds_profile_unset_records_effective_rmw_without_changing_environment(
        evaluator, monkeypatch, environment_value):
    monkeypatch.delenv('RMW_IMPLEMENTATION', raising=False)
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    if environment_value is not None:
        monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', environment_value)
    monkeypatch.setattr(evaluator.rclpy, 'get_rmw_implementation_identifier',
                        lambda: 'rmw_fastrtps_cpp')
    before = dict(evaluator.os.environ)
    conditions = evaluator.dds_execution_conditions()
    assert conditions == dict(rmw_implementation='rmw_fastrtps_cpp',
        rmw_implementation_environment=None, fastrtps_default_profiles_file=dict(
            environment_value=environment_value, status='unset', resolved_path=None, sha256=None))
    assert dict(evaluator.os.environ) == before


def test_dds_profile_records_resolved_path_and_exact_content_hash(evaluator, monkeypatch, tmp_path):
    import hashlib
    profile = tmp_path/'profile.xml'
    payload = b'<profiles>\n  <transport_descriptors/>\n</profiles>\n'
    profile.write_bytes(payload)
    (tmp_path/'selected.xml').symlink_to(profile)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', 'selected.xml')
    monkeypatch.setattr(evaluator.rclpy, 'get_rmw_implementation_identifier',
                        lambda: 'rmw_fastrtps_cpp')
    before = dict(evaluator.os.environ)
    conditions = evaluator.dds_execution_conditions()
    assert conditions['rmw_implementation_environment'] == 'rmw_fastrtps_cpp'
    assert conditions['fastrtps_default_profiles_file'] == dict(
        environment_value='selected.xml', status='readable', resolved_path=str(profile),
        sha256=hashlib.sha256(payload).hexdigest())
    assert dict(evaluator.os.environ) == before


@pytest.mark.parametrize('kind', ['missing', 'directory', 'unreadable'])
def test_dds_explicit_unverifiable_profile_is_rejected(evaluator, monkeypatch, tmp_path, kind):
    profile = tmp_path/'profile.xml'
    if kind == 'directory':
        profile.mkdir()
    elif kind == 'unreadable':
        profile.write_text('<profiles/>')
        def denied(*args, **kwargs):
            raise PermissionError('test unreadable profile')
        monkeypatch.setattr(evaluator.Path, 'open', denied)
    monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', str(profile))
    with pytest.raises(ValueError, match='FASTRTPS_DEFAULT_PROFILES_FILEを監査できません'):
        evaluator.dds_execution_conditions()
