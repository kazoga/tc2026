"""GUIパッケージ全体を新しいインタプリタで収集し、各テストをforkする。

MainWindowと複数のタブはQtWebEngineを間接生成する。GUI、ROS、HTTPのテストを
すべて隔離し、fork元でテスト本体を実行しないことでスレッドとQt状態を持ち込まない。
失敗時には子pytestの出力を表示する。個別実行にもconftestのfork規則が適用される。
"""

import os
from pathlib import Path
import subprocess
import sys

TEST_DIR = Path(__file__).resolve().parent

# Qt の初期化とタイル読み込みを含むため、単体テストとしては長めに取る。
TIMEOUT_S = 600


def test_isolated_console_suite_passes() -> None:
    """本パッケージの全テストが別インタプリタで成功することを確認する。"""
    completed = subprocess.run(
        [
            sys.executable,
            '-m',
            'pytest',
            '-q',
            '-p',
            'no:cacheprovider',
            str(TEST_DIR),
        ],
        capture_output=True,
        text=True,
        timeout=TIMEOUT_S,
        env=dict(os.environ, TC2026_RUN_ISOLATED='1'),
    )
    assert completed.returncode == 0, (
        'robot_console のテストが失敗した。以下は子プロセスの出力。\n'
        f'--- stdout ---\n{completed.stdout}\n--- stderr ---\n{completed.stderr}'
    )
