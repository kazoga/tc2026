#!/usr/bin/env python3
"""YOLOv8 の信号モデルを CPU で実行する ROS 2・5 Hz サンプル。"""

import copy
from pathlib import Path
import threading
import time
import sys

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
import torch
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from ultralytics import YOLO

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from yolo_detector.yolo_inference_core import configure_cpu_threads, predict_native_640x480


SCRIPT_DIR = Path(__file__).resolve().parent
DETECTION_HZ = 5.0


def load_model(model_path: Path):
    """ローカルの YOLOv8 信号モデルを読み込む。"""
    if not model_path.is_file():
        raise FileNotFoundError(f'Model not found: {model_path}')
    model = YOLO(str(model_path))
    if model.names != {0: 'red', 1: 'green', 2: 'mid'}:
        raise ValueError(f'Expected red/green/mid class mapping, received {model.names}')
    return model


def create_outputs(image: np.ndarray, rows, names, header):
    """元画像の画素座標を保った検出メッセージと重畳画像を作る。"""
    array = Detection2DArray()
    array.header = header
    annotated = image.copy()
    for x1, y1, x2, y2, score, class_id in rows:
        class_id = int(class_id)
        detection = Detection2D()
        detection.header = header
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = str(class_id)
        hypothesis.hypothesis.score = float(score)
        detection.results.append(hypothesis)
        detection.bbox.center.position.x = float((x1 + x2) / 2)
        detection.bbox.center.position.y = float((y1 + y2) / 2)
        detection.bbox.size_x = float(x2 - x1)
        detection.bbox.size_y = float(y2 - y1)
        array.detections.append(detection)
        name = names[class_id]
        color = {'red': (0, 0, 255), 'green': (0, 255, 0), 'mid': (160, 160, 160)}[name]
        cv2.rectangle(annotated, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
        cv2.putText(annotated, f'{name}: {score:.2f}', (int(x1), max(15, int(y1)-8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    return array, annotated


class Yolov8Signal5HzSample(Node):
    """受信した最新フレームを最大 5 Hz で一度ずつ検知する。"""

    def __init__(self):
        super().__init__('yolov8_signal_5hz_sample')
        defaults = {
            'model_path': str(SCRIPT_DIR.parent / 'models/tc2026_best_yolov8.pt'),
            'image_topic': '/usb_cam/image_raw',
            'detections_topic': '/sample/traffic_signal/detections',
            'annotated_image_topic': '/sample/traffic_signal/detection_image',
            'confidence_threshold': 0.8,
            'cpu_threads': 4,
            'max_image_age_sec': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        value = lambda name: self.get_parameter(name).value
        self.max_age = float(value('max_image_age_sec'))
        threads = int(value('cpu_threads'))
        confidence = float(value('confidence_threshold'))
        if threads <= 0 or self.max_age <= 0 or not 0 <= confidence <= 1:
            raise ValueError('cpu_threads/max_image_age_sec must be positive; confidence must be 0..1')
        torch.set_num_threads(threads)
        cv2.setNumThreads(1)
        self.confidence = confidence
        self.model = load_model(Path(value('model_path')).expanduser())
        configure_cpu_threads(self.model, threads)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest = None
        self.sequence = 0
        self.processed_sequence = 0
        self.received_at = 0.0
        self.image_group = ReentrantCallbackGroup()
        input_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(
            Image, value('image_topic'), self.image_callback, input_qos,
            callback_group=self.image_group,
        )
        self.detections = self.create_publisher(
            Detection2DArray, value('detections_topic'), 1,
        )
        self.annotated = self.create_publisher(
            Image, value('annotated_image_topic'), image_qos,
        )
        self.timer = self.create_timer(1.0 / DETECTION_HZ, self.detect)
        self.get_logger().info(
            f'YOLOv8 CPU / {DETECTION_HZ:g} Hz / native=640x480 / '
            f'threads={threads}; input={value("image_topic")}'
        )

    def image_callback(self, message):
        """画像はキューに蓄積せず、最新の受信メッセージを保持する。"""
        with self.lock:
            self.latest = message
            self.sequence += 1
            self.received_at = time.monotonic()

    @torch.inference_mode()
    def detect(self):
        with self.lock:
            if self.latest is None or self.sequence == self.processed_sequence:
                return
            if time.monotonic() - self.received_at > self.max_age:
                return
            message = self.latest
            self.processed_sequence = self.sequence
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            result = predict_native_640x480(self.model, image, self.confidence)[0]
            header = copy.deepcopy(message.header)
            array, annotated = create_outputs(
                image, result.boxes.data.cpu().tolist(), self.model.names, header,
            )
            annotated_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            annotated_msg.header = header
            self.detections.publish(array)
            self.annotated.publish(annotated_msg)
        except Exception as exc:
            self.get_logger().error(f'Frame skipped: {exc}', throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    # 短い画像受信と推論を直列化し、ROS コールバックの実行競合を避ける。
    executor = SingleThreadedExecutor()
    try:
        node = Yolov8Signal5HzSample()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
