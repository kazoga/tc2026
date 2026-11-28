"""入力中断と認識の無効化が推論結果へ反映されることを確認する。"""

import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import textwrap

import pytest


def test_pending_frames_and_disable_during_inference():
    if not all(importlib.util.find_spec(name) for name in
               ['torch', 'ultralytics', 'cv_bridge', 'rclpy', 'vision_msgs']):
        pytest.skip('YOLO/ROS dependencies are not available')
    source = Path(__file__).resolve().parents[1]
    script = textwrap.dedent('''
        import sys
        import threading
        from types import SimpleNamespace, MethodType
        import numpy as np
        sys.path.insert(0, sys.argv[1])
        from yolo_detector.yolo_node import YoloDetectorNode

        results = []
        marked = []
        bridge = SimpleNamespace(
            imgmsg_to_cv2=lambda m, **kw: m.image,
            cv2_to_imgmsg=lambda image, **kw: SimpleNamespace(header=None))
        n = SimpleNamespace(
            enabled=True, enabled_value=1, enabled_generation=0,
            latest_image=None, latest_header=None,
            image_lock=threading.Lock(), timer_lock=threading.Lock(), bridge=bridge,
            detection_publisher=SimpleNamespace(publish=results.append),
            detection_image_publisher=SimpleNamespace(publish=marked.append),
            _perform_inference=lambda image: (image, 0.0),
            _create_outputs=lambda image, header: (image, header),
            _log_detection_results=lambda *args: None)
        for name in ['image_callback', 'enabled_callback', 'timer_callback', '_copy_latest_image']:
            setattr(n, name, MethodType(getattr(YoloDetectorNode, name), n))
        def receive(number):
            n.image_callback(SimpleNamespace(image=np.zeros((2,2,3)), header=number))
        def flag(enabled):
            n.enabled_callback(SimpleNamespace(data=int(enabled)))

        receive(1)
        n.timer_callback()
        for _ in range(4): n.timer_callback()
        assert results == [1], 'one camera frame must yield only one inference result'
        receive(2)
        receive(3)
        n.timer_callback()
        assert results == [1,3], 'only the newest pending frame should be evaluated'

        receive(4)
        flag(False)
        receive(5)
        flag(True)
        n.timer_callback()
        assert results == [1,3], 'activation must wait for a new camera frame'

        def disabled_inference(image):
            flag(False)
            return image, 0.0
        n._perform_inference = disabled_inference
        receive(6)
        n.timer_callback()
        assert results == [1,3], 'in-flight result must be discarded after disabling'
        flag(True)
        def restarted_inference(image):
            flag(False)
            flag(True)
            receive(8)
            return image, 0.0
        n._perform_inference = restarted_inference
        receive(7)
        n.timer_callback()
        assert results == [1,3], 'result from an earlier enabled session must be discarded'
        n._perform_inference = lambda image: (image, 0.0)
        n.timer_callback()
        assert results == [1,3,8], 'new pending image must survive an in-flight old inference'
        assert len(marked) == len(results)
    ''')
    result = subprocess.run(
        [sys.executable, '-c', script, str(source)], env=os.environ.copy(),
        capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
