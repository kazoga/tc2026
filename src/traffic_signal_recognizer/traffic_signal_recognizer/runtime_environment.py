"""信号検知の隣接仮想環境と ROS メッセージ overlay を解決する。"""

import os
from pathlib import Path
import sys


def default_python(package_prefix: str) -> str:
    """ワークスペース内の隣接 venv があれば使用する。"""
    prefix = Path(package_prefix)
    for root in (prefix.parent, prefix.parent.parent):
        python = root / 'src/yolo_detector/yolo_detector/.venv/bin/python'
        if python.is_file():
            return str(python)
    return sys.executable


def overlay_environment(python: str) -> dict[str, str]:
    """Python に隣接する ROS overlay を子ノードだけへ渡す。"""
    overlay = Path(python).parent.parent / 'ros_overlay/opt/ros/jazzy'
    site = overlay / f'lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages'
    if not site.is_dir():
        return {}
    return {
        'PYTHONPATH': os.pathsep.join(filter(None, [str(site), os.environ.get('PYTHONPATH', '')])),
        'LD_LIBRARY_PATH': os.pathsep.join(filter(None, [str(overlay / 'lib'), os.environ.get('LD_LIBRARY_PATH', '')])),
    }
