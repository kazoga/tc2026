#!/usr/bin/env bash
# 隣接する仮想環境の YOLO と信号判定ノードを起動する。
set -eo pipefail
sample_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sample_venv="$sample_dir/.venv"
source /opt/ros/jazzy/setup.bash
source "$sample_dir/../../../install/setup.bash"
source "$sample_venv/bin/activate"
sample_overlay="$sample_venv/ros_overlay/opt/ros/jazzy"
if [[ -d "$sample_overlay/lib/python3.12/site-packages" ]]; then
    export PYTHONPATH="$sample_overlay/lib/python3.12/site-packages:${PYTHONPATH:-}"
    export LD_LIBRARY_PATH="$sample_overlay/lib:${LD_LIBRARY_PATH:-}"
fi
exec ros2 launch traffic_signal_recognizer traffic_signal_perception.launch.py \
    "python_executable:=$sample_venv/bin/python" "$@"
