#!/bin/bash
# Entry point for updating the local PTP service after the robot stack has stopped.
set -euo pipefail
tools_dir=$(cd -- "$(dirname -- "$0")" && pwd)
exec bash "$tools_dir/update_clock_service.sh" "$@"
