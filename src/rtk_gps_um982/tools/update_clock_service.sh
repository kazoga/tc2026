#!/bin/bash
# Update local PTP and diagnostics without changing chrony or its clock sources.
set -euo pipefail
if [[ $EUID -ne 0 ]]; then echo 'Run with sudo' >&2; exit 1; fi
if pgrep -f '(^|/)(fastlio_mapping|fusion_node|ypspur-coordinator|ypspur_node|robot_navigator)( |$)' >/dev/null; then
  echo 'Stop localization and motion processes first' >&2; exit 1
fi
repo_dir=$(cd -- "$(dirname -- "$0")/../../.." && pwd)
service_dir=/usr/local/libexec/icart-clock
unit_file=/etc/systemd/system/icart-clock.service
test -f "$unit_file"
test -f "$service_dir/clock_service.py"
test -f "$service_dir/ptp_trial.py"
backup_dir=$(mktemp -d /var/backups/robot-clock-update-XXXXXXXX)
cp -a "$service_dir/clock_service.py" "$service_dir/ptp_trial.py" "$unit_file" "$backup_dir/"
restore() {
  local failure=$?
  trap - ERR
  cp -a "$backup_dir/clock_service.py" "$backup_dir/ptp_trial.py" "$service_dir/" || true
  cp -a "$backup_dir/icart-clock.service" "$unit_file" || true
  systemctl daemon-reload || true
  systemctl restart icart-clock.service || true
  echo "更新に失敗しました。退避したコード・設定の復元を試みました: $backup_dir" >&2
  exit "$failure"
}
trap restore ERR
systemctl stop icart-clock.service
install -m 644 "$repo_dir/src/rtk_gps_um982/rtk_gps_um982/clock_service.py" "$service_dir/"
install -m 644 "$repo_dir/src/rtk_gps_um982/rtk_gps_um982/ptp_trial.py" "$service_dir/"
python3 - "$unit_file" <<'PY'
from pathlib import Path
import sys
unit = Path(sys.argv[1])
lines = []
section = ''
for line in unit.read_text().splitlines():
    if line.startswith('['):
        section = line
    if section == '[Unit]':
        key, sep, value = line.partition('=')
        if key == 'Description':
            line = 'Description=i-Cart local PTP and optional NTP diagnostics'
        elif sep and key in ('After', 'Wants'):
            dependencies = [name for name in value.split()
                            if name not in ('network-online.target', 'chrony.service')]
            if key == 'After' and 'network.target' not in dependencies:
                dependencies.append('network.target')
            line = key + '=' + ' '.join(dependencies)
    lines.append(line)
unit.write_text('\n'.join(lines) + '\n')
PY
systemctl daemon-reload
systemctl start icart-clock.service
python3 - <<'PY'
import json
from pathlib import Path
import time
status = Path('/run/icart-clock/status.json')
boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
deadline = time.monotonic() + 30
while time.monotonic() < deadline:
    try:
        state = json.loads(status.read_text())
        age = time.monotonic() - float(state['checked_monotonic'])
        if (state.get('status_version') == 3 and state.get('motion_gate_enabled') is False
                and state.get('boot_id') == boot and 0 <= age <= 3):
            break
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        pass
    time.sleep(.2)
else:
    raise SystemExit('新しい時刻診断サービスの状態更新を確認できませんでした。')
PY
systemctl is-active --quiet icart-clock.service
trap - ERR
printf '時刻サービスを更新しました。NTP同期は走行とPTP配信の条件に使用しません。\nバックアップ: %s\n' "$backup_dir"
