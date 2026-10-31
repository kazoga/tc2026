"""Isolated DDS graph: publish telemetry only, never actuator commands or audio."""
import json
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tc_route_msgs.msg import DriveModeStatus, FollowerState, NavigationStatus, AvoidanceStatus

from robot_voice.voice_node import VoiceNode


def test_ros_stop_resume_avoidance_and_live_waypoint_toggle(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '221')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init(args=['--ros-args', '-p', 'audio_enabled:=false'])
    voice = VoiceNode()
    peer = rclpy.create_node('voice_test_inputs')
    executor = SingleThreadedExecutor()
    executor.add_node(voice); executor.add_node(peer)
    events, status = [], []
    peer.create_subscription(String, '/robot_voice/events', lambda m: events.append(json.loads(m.data)), 10)
    peer.create_subscription(String, '/robot_voice/status', lambda m: status.append(json.loads(m.data)), 10)
    command = peer.create_publisher(String, '/robot_voice/command', 10)
    drive = DriveModeStatus(mode=DriveModeStatus.MODE_AUTONOMOUS,
                            output_source=DriveModeStatus.SOURCE_AUTONOMOUS_CMD)
    follower = FollowerState(state='RUNNING', active_waypoint_index=11, active_waypoint_label='12')
    nav = NavigationStatus(state='tracking')
    odom = Odometry()
    entries = [(drive, '/drive_mode_status'), (follower, '/follower_state'),
               (nav, '/navigation_status'), (odom, '/ypspur_ros/odom')]
    publishers = [(message, peer.create_publisher(type(message), topic, 10)) for message, topic in entries]
    avoidance = peer.create_publisher(AvoidanceStatus, '/avoidance_status', 10)
    def pump(seconds=.4):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            for message, publisher in publishers:
                message.header.stamp = peer.get_clock().now().to_msg()
                publisher.publish(message)
            for _ in range(12):
                executor.spin_once(timeout_sec=0.)
            time.sleep(.02)
    def heard(text):
        return sum(e['text'] == text and e['phase'] == 'queued' for e in events)
    try:
        deadline = time.monotonic()+5.
        while not status and time.monotonic() < deadline:
            pump(.1)
        assert status and status[-1]['audio_enabled'] is False
        assert not status[-1]['announce_waypoints']
        pump(.3)
        drive.output_linear_x = odom.twist.twist.linear.x = .4
        pump(.5)
        assert heard('走行を開始します') == 1, (events, voice.engine.samples)
        drive.output_linear_x = odom.twist.twist.linear.x = 0.
        nav.state = 'obstacle_stop'; pump()
        assert heard('障害物のため停止します') == 1
        nav.state = 'tracking'; pump()
        assert not heard('走行を再開します')
        drive.output_linear_x = odom.twist.twist.linear.x = .4
        pump(.5)
        assert heard('走行を再開します') == 1
        command.publish(String(data='waypoints_on')); pump()
        assert heard('12') == 1
        command.publish(String(data='waypoints_off')); pump()
        follower.active_waypoint_index = 12; follower.active_waypoint_label = '13'; pump()
        assert not heard('13')
        plan = AvoidanceStatus(source='route_follower', plan_id='test:1', phase='active',
                               side='left', lateral_distance_m=1.2)
        plan.header.stamp = peer.get_clock().now().to_msg()
        avoidance.publish(plan); pump()
        assert heard('左へ約1.2メートル回避します') == 1
        plan.phase = 'completed'; plan.header.stamp = peer.get_clock().now().to_msg()
        avoidance.publish(plan); pump()
        assert heard('回避を終了しました') == 1
        # No cmd_vel publisher exists on this isolated graph.
        assert all('cmd_vel' not in name for name, _ in peer.get_topic_names_and_types())
    finally:
        executor.shutdown()
        peer.destroy_node(); voice.destroy_node(); rclpy.shutdown()
