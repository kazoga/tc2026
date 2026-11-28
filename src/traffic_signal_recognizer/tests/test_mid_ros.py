"""消灯の判定と重畳メッセージを隔離した ROS プロセスで確認する。"""

import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import textwrap

import pytest


def test_mid_ros_output_and_green_recovery(tmp_path):
    if not all(importlib.util.find_spec(name) for name in
               ['rclpy', 'vision_msgs', 'tc_perception_msgs', 'tc_diagnostics']):
        pytest.skip('ROS signal recognition dependencies are not available')
    script = textwrap.dedent('''
        import sys
        import time
        sys.path.insert(0, sys.argv[1])
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Int32
        from tc_perception_msgs.msg import PerceptionOverlay
        from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
        from traffic_signal_recognizer.traffic_signal_recognizer_node import TrafficSignalRecognizerNode
        rclpy.init()
        recognizer = TrafficSignalRecognizerNode()
        probe = rclpy.create_node('mid_ros_test_probe')
        decisions, overlays = [], []
        probe.create_subscription(Int32, '/sig_recog', lambda m: decisions.append(m.data), 10)
        probe.create_subscription(PerceptionOverlay, '/perception/traffic_signal/overlay',
            overlays.append, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        def spin(duration):
            end = time.monotonic()+duration
            while time.monotonic() < end:
                rclpy.spin_once(probe, timeout_sec=0.01)
                rclpy.spin_once(recognizer, timeout_sec=0.01)
        try:
            spin(1.0)
            recognizer._recog_flag_callback(Int32(data=1))
            for index, class_id in enumerate([1,1,1,2,1,1,1]):
                message = Detection2DArray()
                message.header.frame_id = 'signal_test'
                message.header.stamp.sec = index+1
                detection = Detection2D()
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = str(class_id)
                hypothesis.hypothesis.score = 0.95
                detection.results.append(hypothesis)
                message.detections.append(detection)
                recognizer._detections_callback(message)
                spin(0.15)
            assert decisions == [2,2,1,2,2,2,1], decisions
            assert len(overlays) == 7, len(overlays)
            off = overlays[3]
            assert off.detections[0].label == 'mid' and off.detections[0].adopted
            assert off.decision == 2 and off.decision_text == 'STOP'
            assert off.status_note == '消灯 (mid)'
            assert off.header.frame_id == 'signal_test' and off.header.stamp.sec == 4
            print('ROS: green x3 -> GO; mid -> STOP / 消灯; green x3 -> GO')
        finally:
            recognizer.destroy_node()
            probe.destroy_node()
            rclpy.shutdown()
    ''')
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(170 + os.getpid() % 50),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_LOG_DIR=str(tmp_path / 'ros'))
    result = subprocess.run(
        [sys.executable, '-c', script, str(Path(__file__).resolve().parents[1])],
        env=env, capture_output=True, text=True, timeout=15,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    print(result.stdout.strip())
