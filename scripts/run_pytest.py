#!/usr/bin/env python3
"""pytest.ini の各対象を独立したPythonプロセスで実行する。

ROS通信の初期化後にforkするとDDSのロックを引き継ぐ。
Qtを含むfork使用試験が他パッケージのROS初期化状態を共有しないよう対象ごとに隔離する。
追加の pytest オプションはコマンドラインから渡せる。
各対象の上限は600秒。中断・期限切れ時はプロセス群へSIGTERMを送り、
最大5秒待ってSIGKILLで残る子孫も回収する。
"""

import configparser
import os
import signal
import subprocess
import sys
from pathlib import Path

TARGET_TIMEOUT_SEC = 600
STOP_GRACE_SEC = 5


def stop_process_group(process) -> None:
    """pytest本体が先に終了しても、同じgroupの子孫を回収する。"""
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=STOP_GRACE_SEC)
    except subprocess.TimeoutExpired:
        pass
    finally:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    config = configparser.ConfigParser()
    config.read(root / 'pytest.ini')
    targets = config['pytest']['testpaths'].split()
    failed = False
    env = dict(os.environ)
    env.setdefault('ROS_DOMAIN_ID', '193')
    env.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    for target in targets:
        command = [sys.executable, '-m', 'pytest', target, *sys.argv[1:]]
        print('Running:', ' '.join(command), flush=True)
        with subprocess.Popen(command, cwd=root, env=env, start_new_session=True) as process:
            try:
                code = process.wait(timeout=TARGET_TIMEOUT_SEC)
                failed = failed or code != 0
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
                stop_process_group(process)
                if isinstance(exc, KeyboardInterrupt):
                    return 130
                print(f'{target}: pytest exceeded {TARGET_TIMEOUT_SEC} seconds', file=sys.stderr, flush=True)
                failed = True
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
