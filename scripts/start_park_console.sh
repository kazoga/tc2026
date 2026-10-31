#!/usr/bin/env bash
# 通常GUIを開く。実機構成は画面上の明示操作で起動する。
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$workspace"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
console_python=${PARK_CONSOLE_PYTHON:-$HOME/.cache/tc2026-console-venv/bin/python}
if [[ ! -x "$console_python" ]]; then
  echo 'GUI用Pythonがありません。PARK_CONSOLE_PYTHONにPyQt5/QtWebEngineを導入したPythonを指定してください。' >&2
  exit 1
fi
exec "$console_python" -m robot_console.ui_qt_main "$@"
