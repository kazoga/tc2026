"""Exercise the updater in a temporary filesystem with fake service commands."""
import os
from pathlib import Path
import shutil
import subprocess

import pytest


@pytest.mark.parametrize('scenario', ['offline_success', 'start_failure', 'robot_running'])
def test_service_update_and_rollback_without_system_changes(tmp_path, scenario):
    package = Path(__file__).parents[1]
    tools = tmp_path/'repo/src/rtk_gps_um982/tools'
    source = tools.parent/'rtk_gps_um982'
    source.mkdir(parents=True)
    tools.mkdir()
    service = tmp_path/'service'
    service.mkdir()
    backups = tmp_path/'backups'
    backups.mkdir()
    modules = ('clock_service.py', 'ptp_trial.py')
    for name in modules:
        shutil.copyfile(package/'rtk_gps_um982'/name, source/name)
        (service/name).write_text('previous ' + name)
    unit = tmp_path/'icart-clock.service'
    original_unit = ('[Unit]\nDescription=clock\n'
                     'After=network-online.target chrony.service custom.service\n'
                     'Wants=network-online.target chrony.service other.service\n'
                     '[Service]\nExecStart=/usr/bin/python3 clock_service.py --interface eth0\n')
    unit.write_text(original_unit)
    status = tmp_path/'status.json'
    commands = tmp_path/'commands.txt'
    script = (package/'tools/update_clock_service.sh').read_text()
    # Only this isolated test copy skips the privilege guard. All mutable paths
    # and system commands point into tmp_path; the real updater is unchanged.
    guard = "if [[ $EUID -ne 0 ]]; then echo 'Run with sudo' >&2; exit 1; fi"
    assert guard in script
    script = script.replace(guard, ':')
    for old, new in [('/usr/local/libexec/icart-clock', service),
                     ('/etc/systemd/system/icart-clock.service', unit),
                     ('/var/backups', backups), ('/run/icart-clock/status.json', status)]:
        script = script.replace(old, str(new))
    updater = tools/'update_clock_service.sh'
    updater.write_text(script)
    fake_bin = tmp_path/'bin'
    fake_bin.mkdir()
    systemctl = fake_bin/'systemctl'
    systemctl.write_text('''#!/usr/bin/python3
import json
import os
from pathlib import Path
import sys
import time
command = ' '.join(sys.argv[1:])
with open(os.environ['CLOCK_TEST_COMMANDS'], 'a') as log:
    log.write(command + '\\n')
if command == 'start icart-clock.service':
    if os.environ['CLOCK_TEST_SCENARIO'] == 'start_failure':
        raise SystemExit(1)
    Path(os.environ['CLOCK_TEST_STATUS']).write_text(json.dumps(dict(
        checked_monotonic=time.monotonic(),
        boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
        status_version=3, motion_gate_enabled=False, ready=False,
        clock_ready=False, ptp_running=False)))
''')
    systemctl.chmod(0o755)
    pgrep = fake_bin/'pgrep'
    pgrep.write_text('#!/bin/sh\n[ "$CLOCK_TEST_SCENARIO" = robot_running ]\n')
    pgrep.chmod(0o755)
    env = dict(os.environ, PATH=str(fake_bin)+os.pathsep+os.environ['PATH'],
               CLOCK_TEST_SCENARIO=scenario, CLOCK_TEST_STATUS=str(status),
               CLOCK_TEST_COMMANDS=str(commands))
    result = subprocess.run(['bash', str(updater)], env=env, capture_output=True,
                            text=True, timeout=10)
    calls = commands.read_text() if commands.exists() else ''
    assert 'chrony' not in calls
    if scenario == 'offline_success':
        assert result.returncode == 0, result.stderr
        for name in modules:
            assert (service/name).read_bytes() == (source/name).read_bytes()
        updated = unit.read_text()
        assert 'After=custom.service network.target' in updated
        assert 'Wants=other.service' in updated
        assert 'chrony.service' not in updated and 'network-online.target' not in updated
        assert original_unit.split('[Service]')[1] == updated.split('[Service]')[1]
        assert 'restart icart-clock.service' not in calls
    else:
        assert result.returncode != 0
        assert unit.read_text() == original_unit
        for name in modules:
            assert (service/name).read_text() == 'previous ' + name
        if scenario == 'start_failure':
            assert 'restart icart-clock.service' in calls
        else:
            assert not calls and not list(backups.iterdir())
