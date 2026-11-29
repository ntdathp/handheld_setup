#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/ros_env.sh"
if [[ -f "$root/install/local_setup.bash" ]]; then source "$root/install/local_setup.bash"; fi
export QT_QPA_PLATFORM=offscreen
cd "$root/gui"
/usr/bin/python3 -m unittest test_capture_gui test_capture_static_calib test_lidar_overlay test_esp32_sync -v
