"""ROSグラフを起動せず、時系列写真の選択と実カメラ形式の変換を確認する。"""

from types import SimpleNamespace as NS

import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from avoidance_advisor.avoidance_advisor_node import AvoidanceAdvisorNode


def test_history_selects_four_chronological_images_and_ignores_expired_ones():
    node = NS(_message_age_sec=lambda message: message.age)
    frames = [NS(age=age) for age in (13., 11., 10., 6., 4., 3., 1., 0.)]
    selected = AvoidanceAdvisorNode._select_camera_history(node, frames)
    assert [message.age for message in selected] == [10., 6., 3., 0.]


def test_short_history_is_not_duplicated():
    node = NS(_message_age_sec=lambda message: message.age)
    message = NS(age=.1)
    assert AvoidanceAdvisorNode._select_camera_history(node, [message]) == [message]


def test_yuyv_photo_is_encoded_as_a_real_png():
    message = Image(height=1, width=2, encoding='yuyv', step=4, data=[120, 128, 160, 128])
    node = NS(_message_age_sec=lambda message: .1, _bridge=CvBridge(),
              get_parameter=lambda name: NS(value=5.),
              get_logger=lambda: NS(warn=lambda *args: None))
    files = {}
    assert AvoidanceAdvisorNode._encode_image(node, message, files, 'camera.png') == 'camera.png'
    actual = cv2.imdecode(np.frombuffer(files['camera.png'], np.uint8), cv2.IMREAD_COLOR)
    expected = cv2.cvtColor(np.array([120, 128, 160, 128], np.uint8).reshape(1, 2, 2), cv2.COLOR_YUV2BGR_YUY2)
    assert np.array_equal(actual, expected)


def test_missing_photos_never_invoke_gpt():
    node = NS(_layer_observation=None, _camera_image=None,
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=100000000000)),
              _camera_history=[], _scan_history=[], _pose_history=[],
              _camera_lock=__import__('threading').Lock(),
              _select_camera_history=lambda images: [], _build_request=lambda goal, layers: None,
              _encode_image=lambda *args: None,
              _finish=lambda handle, advice, reason, identifier: reason)
    result = AvoidanceAdvisorNode._execute(node, NS(request=NS()))
    assert result == 'missing_or_stale_observation'
