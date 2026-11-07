"""USBカメラの色形式と行パディングを実画素値で検証する。"""
from types import SimpleNamespace as NS

import pytest

from robot_console.utils.image_tools import convert_image_message


def message(encoding, data, *, width=2, height=1, step=0):
    return NS(encoding=encoding, data=bytes(data), width=width, height=height, step=step)


@pytest.mark.parametrize('encoding', ['yuv422_yuy2', 'yuyv', 'yuy2'])
def test_yuyv_camera_black_white_and_red(encoding):
    image = convert_image_message(message(encoding, [16, 128, 235, 128]))
    assert image.mode == 'RGB' and image.size == (2, 1)
    assert list(image.getdata()) == [(0, 0, 0), (255, 255, 255)]
    red = convert_image_message(message(encoding, [81, 90, 81, 240]))
    for r, g, b in red.getdata():
        assert r >= 250 and g <= 3 and b <= 3


@pytest.mark.parametrize('encoding', ['yuv422', 'uyvy'])
def test_uyvy_byte_order(encoding):
    red = convert_image_message(message(encoding, [90, 81, 240, 81]))
    for r, g, b in red.getdata():
        assert r >= 250 and g <= 3 and b <= 3


def test_yuyv_row_padding_is_not_interpreted_as_next_row_pixels():
    image = convert_image_message(message('yuv422_yuy2',
        [16, 128, 16, 128, 99, 99, 235, 128, 235, 128, 99, 99], height=2, step=6))
    assert list(image.getdata()) == [(0, 0, 0)]*2 + [(255, 255, 255)]*2


@pytest.mark.parametrize('msg', [
    message('yuv422_yuy2', [16, 128], width=1),
    message('yuv422_yuy2', [16, 128]),
    message('yuv422_yuy2', [16, 128, 16, 128], step=3),
    message('unknown', [0]*8),
])
def test_invalid_frames_return_no_image(msg):
    assert convert_image_message(msg) is None


@pytest.mark.parametrize('encoding,data,expected', [
    ('rgb8', [255, 0, 0, 0, 255, 0], [(255, 0, 0), (0, 255, 0)]),
    ('bgr8', [0, 0, 255, 0, 255, 0], [(255, 0, 0), (0, 255, 0)]),
    ('rgba8', [255, 0, 0, 128, 0, 255, 0, 255], [(255, 0, 0, 128), (0, 255, 0, 255)]),
    ('bgra8', [0, 0, 255, 128, 0, 255, 0, 255], [(255, 0, 0, 128), (0, 255, 0, 255)]),
    ('mono8', [0, 255], [0, 255]),
])
def test_existing_color_encodings_remain_supported(encoding, data, expected):
    assert list(convert_image_message(message(encoding, data)).getdata()) == expected
