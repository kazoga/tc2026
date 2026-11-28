#!/usr/bin/env bash
# スクリプトと同じ階層の仮想環境で ROS 2 サンプルを起動する。
set -eo pipefail
sample_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sample_venv="$sample_dir/.venv"
source /opt/ros/jazzy/setup.bash
source "$sample_venv/bin/activate"
sample_overlay="$sample_venv/ros_overlay/opt/ros/jazzy"
if [[ -d "$sample_overlay/lib/python3.12/site-packages" ]]; then
    export PYTHONPATH="$sample_overlay/lib/python3.12/site-packages:${PYTHONPATH:-}"
    export LD_LIBRARY_PATH="$sample_overlay/lib:${LD_LIBRARY_PATH:-}"
fi
exec "$sample_venv/bin/python" "$sample_dir/yolov8_5hz_sample_node.py" "$@"
