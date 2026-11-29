#!/usr/bin/env bash
# Arm the ESP32 clock and maintain its heartbeat; Ctrl+C requests an acknowledged X stop.
set -eo pipefail
clock_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$clock_workspace/scripts/ros_env.sh"
if [[ ! -f "$clock_workspace/install/local_setup.bash" ]]; then
  printf 'ERROR: Build the ROS workspace first: %s\n' "$clock_workspace" >&2
  exit 1
fi
source "$clock_workspace/install/local_setup.bash"
if ! ros2 pkg prefix livox_flir_sync >/dev/null 2>&1; then
  printf '%s\n' 'ERROR: Build the clock package: colcon build --symlink-install --packages-select livox_flir_sync' >&2
  exit 1
fi
exec ros2 launch livox_flir_sync sync.launch.py "$@"
