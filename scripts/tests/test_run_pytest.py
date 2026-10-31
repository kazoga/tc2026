"""同名テストと共有モジュールがある別パッケージを隔離して実行する。"""
from pathlib import Path
import importlib.util
import os
import shutil
import signal
import subprocess
import sys
import time

import pytest


def load_runner():
    path = Path(__file__).resolve().parents[1] / 'run_pytest.py'
    spec = importlib.util.spec_from_file_location('workspace_test_runner', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def process_is_running(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().split(')')[-1].split()[0] != 'Z'
    except (FileNotFoundError, ProcessLookupError):
        return False


def test_runner_isolates_each_configured_target(tmp_path):
    runner = Path(__file__).resolve().parents[1] / 'run_pytest.py'
    destination = tmp_path / 'scripts/run_pytest.py'
    destination.parent.mkdir()
    shutil.copyfile(runner, destination)
    (tmp_path / 'pytest.ini').write_text('[pytest]\ntestpaths =\n    package_a\n    package_b\n')
    for name in ('package_a', 'package_b'):
        directory = tmp_path / name
        directory.mkdir()
        # 同じ名前でも別々に収集し、プロセス状態を持ち越さない。
        (directory / 'test_shared_name.py').write_text('''
import builtins
def test_fresh_process():
    assert not getattr(builtins, 'package_initialized', False)
    builtins.package_initialized = True
''')
    result = subprocess.run([sys.executable, str(destination), '-q'],
                            capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.count('1 passed') == 2


@pytest.mark.parametrize('leader_ignores_term', [False, True])
def test_stop_reaps_resistant_descendants_even_after_leader_exits(tmp_path, leader_ignores_term):
    runner = load_runner()
    runner.STOP_GRACE_SEC = .1
    pid_file = tmp_path/'child.pid'
    child = (
        'import os, signal, sys, time; from pathlib import Path; '
        'signal.signal(signal.SIGTERM, signal.SIG_IGN); '
        'Path(sys.argv[1]).write_text(str(os.getpid())); time.sleep(30)'
    )
    command = (
        'import subprocess, signal, sys, time; '
        + ('signal.signal(signal.SIGTERM, signal.SIG_IGN); ' if leader_ignores_term else '')
        + f'subprocess.Popen([sys.executable, "-c", {child!r}, sys.argv[1]]); time.sleep(30)'
    )
    process = subprocess.Popen([sys.executable, '-c', command, str(pid_file)], start_new_session=True)
    child_pid = None
    try:
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            try:
                child_pid = int(pid_file.read_text())
                break
            except (FileNotFoundError, ValueError):
                time.sleep(.01)
        assert child_pid is not None, 'dummy child did not start'
        runner.stop_process_group(process)
        assert process.returncode is not None
        deadline = time.monotonic()+.5
        while process_is_running(child_pid) and time.monotonic() < deadline:
            time.sleep(.01)
        assert not process_is_running(child_pid)
    finally:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=2)
