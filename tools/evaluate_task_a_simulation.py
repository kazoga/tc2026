#!/usr/bin/env python3
"""Aの実経路を差動二輪シミュレータと実ROSノードで追従し、出口復帰も評価する。

実ドライバは起動しない。専用DDS domainとlocalhost discoveryを用い、起動した
プロセスだけを回収する。測位・障害物・物理非常停止回路の評価は対象外。
"""
import argparse
from collections import Counter
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import yaml


class EvaluationInterrupted(KeyboardInterrupt):
    def __init__(self, signum):
        self.signum = signum


def live_process_groups(group_ids):
    """回収済み親PIDに依存せず、Linux上の実行中の子孫をプロセス群で調べる。"""
    groups = {int(group_id): [] for group_id in group_ids}
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / 'stat').read_text()
            fields = stat[stat.rfind(')') + 2:].split()
            state, group_id = fields[0], int(fields[2])
        except (OSError, ValueError, IndexError):
            continue
        if group_id in groups and state not in ('Z', 'X'):
            groups[group_id].append(int(entry.name))
    return {group_id: members for group_id, members in groups.items() if members}


def run(args):
    workspace = Path(__file__).resolve().parents[1]
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    lock_path = Path('/tmp') / f'tc2026-task-a-domain-{os.getuid()}-{args.domain}.lock'
    with lock_path.open('a+') as domain_lock:
        try:
            fcntl.flock(domain_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            result = dict(case=args.case, domain=args.domain, stage='domain_in_use',
                          **{'pass': False}, message='同じDDS domainの評価が実行中です。')
            (output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
            print(json.dumps(result, ensure_ascii=False), flush=True)
            return 1
        old_term_handler = signal.getsignal(signal.SIGTERM)
        def interrupt(signum, _frame):
            raise EvaluationInterrupted(signum)
        signal.signal(signal.SIGTERM, interrupt)
        try:
            return run_isolated(args, workspace, output)
        finally:
            signal.signal(signal.SIGTERM, old_term_handler)


def run_isolated(args, workspace, output):
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      ROS_LOG_DIR=str(output / 'ros'))
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from tc_route_msgs.msg import FollowerState, Route
    from robot_console.core.console_core import ConsoleCore
    from robot_console.ros.console_node import start_ros_thread

    route_dir = workspace / 'src/route_planner/routes/tsukuba2026_5m'
    settings = [
        ('route_planner', 'route_planner', dict(
            config_yaml_path=str(route_dir / 'route_config_task_a.yaml'),
            csv_base_dir=str(route_dir), projection_config_path=str(route_dir / 'projection.yaml')), []),
        ('route_manager', 'route_manager', dict(start_label='E04', goal_label='WP0753',
            checkpoint_labels=[''], task_a_enabled=True, task_a_entry_label='E04',
            task_a_exit_label='WP0739'), []),
        ('route_follower', 'route_follower', dict(start_immediately=False, use_ai_advice=False), []),
        ('drive_mode_manager', 'drive_cmd_mux_node', dict(initial_mode='autonomous'), []),
        ('robot_navigator', 'robot_navigator', dict(require_motion_limits=True,
            log_csv_path=str(output / 'navigation.csv'), obstacle_timeout_sec=0.),
            ['-r', 'cmd_vel:=/cmd_vel/autonomous']),
        ('robot_navigator', 'robot_simulator', dict(enable_glitch_trigger=False, cycle_hz=50.),
            ['-r', '/cmd_vel:=/simulation/motion_cmd']),
    ]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    core = ConsoleCore(log_directory=str(output / 'console'))
    handle = start_ros_thread(core, node_name='task_a_simulation_console')
    probe = rclpy.create_node('task_a_simulation_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(probe)
    command = Twist()
    odom_speed = math.inf
    physical_stop = False
    states = []
    last_state = None
    route = None
    stop_pub = probe.create_publisher(Twist, '/simulation/motion_cmd', 10)
    began = time.monotonic()
    telemetry = (output / 'telemetry.jsonl').open('w')

    def event(kind, data):
        telemetry.write(json.dumps(dict(wall_s=time.monotonic()-began, kind=kind, data=data),
                                   ensure_ascii=False) + '\n')
        telemetry.flush()

    def on_state(msg):
        nonlocal last_state
        key = (msg.route_version, msg.active_waypoint_index, msg.active_waypoint_label, msg.state)
        if key != last_state:
            states.append(key)
            event('follower', key)
            last_state = key

    def on_cmd(msg):
        nonlocal command
        command = msg

    def on_odom(msg):
        nonlocal odom_speed
        velocity = msg.twist.twist
        odom_speed = max(math.hypot(velocity.linear.x, velocity.linear.y), abs(velocity.angular.z))

    def on_route(msg):
        nonlocal route
        route = msg
        event('route', dict(version=msg.version, start=msg.start_index,
                           manual=msg.require_manual_start, labels=[w.label for w in msg.waypoints]))

    probe.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    probe.create_subscription(Odometry, '/odom', on_odom, 10)
    probe.create_subscription(FollowerState, '/follower_state', on_state, 10)
    probe.create_subscription(Route, '/active_route', on_route,
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    probe.create_timer(.02, lambda: stop_pub.publish(Twist() if physical_stop else command))
    processes, streams = [], []
    result = dict(case=args.case, domain=args.domain, pass_=False, stage='startup',
                  limitation='理想自己位置・障害物なしの2D運動学。実機非常停止回路は評価しない。')
    start_sent = False
    e04_since = None
    e04_resumed = False
    stop_since = None
    recovery_requested = False
    recovery_ready_since = None
    recovery_start_sent = False
    initial_version = None
    zero_hold_max = 0.
    last_report = 0.
    finished_since = None
    try:
        allowed_nodes = {('task_a_simulation_console', '/'), ('task_a_simulation_probe', '/')}
        discovery_deadline = time.monotonic() + 2.
        while time.monotonic() < discovery_deadline:
            executor.spin_once(timeout_sec=.05)
            nodes = Counter(probe.get_node_names_and_namespaces())
            unexpected = [dict(name=name, namespace=namespace, count=count)
                          for (name, namespace), count in nodes.items()
                          if (name, namespace) not in allowed_nodes or count > 1]
            if unexpected:
                result.update(stage='domain_not_empty', unexpected_nodes=unexpected)
                event('domain_not_empty', unexpected)
                break
        if result['stage'] == 'domain_not_empty':
            return 1
        for package, executable, params, remaps in settings:
            parameter_file = output / (executable + '.yaml')
            parameter_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
            stream = (output / (executable + '.log')).open('w')
            streams.append(stream)
            cmd = ['ros2', 'run', package, executable, '--ros-args', '--params-file', str(parameter_file), *remaps]
            processes.append(subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT,
                                              start_new_session=True))
        while time.monotonic() - began < args.timeout:
            executor.spin_once(timeout_sec=.02)
            now = time.monotonic()
            snapshot = core.build_snapshot()
            follower = snapshot.follower_state
            if any(p.poll() is not None for p in processes):
                result['stage'] = 'process_exit'
                break
            if route is None and now-began > 30.:
                result['stage'] = 'route_unavailable'
                break
            if route is not None and not start_sent and now-began > 4.:
                core.send_manual_start(True)
                start_sent = True
                initial_version = route.version
                event('start', initial_version)
            if follower.state == 'WAITING_STOP' and follower.active_waypoint_label == 'E04':
                if e04_since is None:
                    e04_since = now
                if now-e04_since >= 2. and odom_speed < .03 and not e04_resumed:
                    core.send_manual_start(True)
                    e04_resumed = True
                    result['e04_wait_s'] = now-e04_since
                    event('e04_resume', {})
            if args.case == 'exit_recovery' and e04_resumed:
                gate_index = next((i for i, wp in enumerate(route.waypoints) if wp.label == 'G'), -1)
                if (not physical_stop and not recovery_requested and gate_index >= 0
                        and follower.active_waypoint_index >= gate_index + 1):
                    physical_stop = True
                    stop_since = now
                    result['stage'] = 'simulated_emergency_stop'
                    event('simulated_emergency_stop', dict(remaining_command=command.linear.x))
                if (physical_stop and not recovery_requested and odom_speed < .01
                        and now-stop_since > 1.):
                    result['command_at_recovery_request'] = [command.linear.x, command.angular.z]
                    core.resume_task_a_exit()
                    recovery_requested = True
                    event('exit_recovery_request', snapshot.task_a_recovery)
                recovery = snapshot.task_a_recovery
                if recovery_requested and recovery.get('recovery_state') == 'ready' and recovery_ready_since is None:
                    recovery_ready_since = now
                    result['recovery'] = dict(recovery)
                    event('exit_recovery_ready', recovery)
                if recovery_ready_since is not None and not recovery_start_sent:
                    zero_hold_max = max(zero_hold_max, abs(command.linear.x), abs(command.angular.z))
                    if now-recovery_ready_since >= 3.:
                        result['post_recovery_before_start_max_cmd'] = zero_hold_max
                        physical_stop = False
                        core.send_manual_start(True)
                        recovery_start_sent = True
                        event('recovery_manual_start', {})
            if follower.state == 'ERROR' and not recovery_requested:
                result['stage'] = 'follower_error'
                break
            if follower.state == 'FINISHED':
                if finished_since is None:
                    finished_since = now
                if now-finished_since > 2.:
                    labels = []
                    for version, index, label, state in states:
                        if state == 'RUNNING' and (not labels or labels[-1] != label):
                            labels.append(label)
                    result['visited_landmarks'] = [x for x in labels if x in ('E04', 'G', 'O2', 'O11', 'WP0739', 'WP0753')]
                    normal_ok = (args.case == 'normal' and labels.count('G') == 2
                                 and labels.count('O2') == 2 and labels.count('O11') == 1)
                    resumed_labels = [label for version, _, label, _ in states if version != initial_version]
                    recovery_ok = (args.case == 'exit_recovery' and recovery_start_sent
                        and zero_hold_max < .01 and 'WP0739' in resumed_labels
                        and not {'G', 'O2', 'O11'}.intersection(resumed_labels))
                    result.update(pass_=bool(e04_resumed and (normal_ok or recovery_ok)), stage='finished')
                    break
            if now-last_report > 15.:
                last_report = now
                print(json.dumps(dict(elapsed=round(now-began, 1), state=follower.state,
                    label=follower.active_waypoint_label, recovery=snapshot.task_a_recovery), ensure_ascii=False), flush=True)
        else:
            result['stage'] = 'timeout'
    except KeyboardInterrupt as interrupted:
        result.update(pass_=False, stage='interrupted', interrupted_signal=int(
            getattr(interrupted, 'signum', signal.SIGINT)))
        event('interrupted', dict(signal=result['interrupted_signal']))
    finally:
        old_int_handler = signal.signal(signal.SIGINT, signal.SIG_IGN)
        old_term_handler = signal.signal(signal.SIGTERM, signal.SIG_IGN)
        physical_stop = True
        if rclpy.ok():
            stop_pub.publish(Twist())
        for sig, timeout in [(signal.SIGINT, 8.), (signal.SIGTERM, 3.), (signal.SIGKILL, 2.)]:
            for process in reversed(processes):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic()+timeout
            while time.monotonic() < deadline:
                for process in processes:
                    process.poll()
                if not live_process_groups(p.pid for p in processes):
                    break
                time.sleep(.1)
        for process in processes:
            process.poll()
        remaining = live_process_groups(p.pid for p in processes)
        result.update(elapsed_s=time.monotonic()-began, remaining_process_groups=list(remaining),
                      remaining_processes=remaining,
                      exit_codes=[p.returncode for p in processes], states=states)
        result['pass'] = result.pop('pass_') and not remaining
        (output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
        telemetry.close()
        for stream in streams:
            stream.close()
        executor.shutdown()
        probe.destroy_node()
        handle.stop()
        core.shutdown()
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT, old_int_handler)
        signal.signal(signal.SIGTERM, old_term_handler)
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case', choices=['normal', 'exit_recovery'], default='normal')
    parser.add_argument('--domain', type=int, choices=range(190, 220), default=198)
    parser.add_argument('--timeout', type=float, default=700.)
    arguments = parser.parse_args()
    if not math.isfinite(arguments.timeout) or arguments.timeout <= 0:
        parser.error('timeoutは有限の正値が必要')
    raise SystemExit(run(arguments))
