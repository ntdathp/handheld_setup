#!/usr/bin/env bash
set -eo pipefail
tool_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$tool_dir/../src/livox_pointcloud_bridge/package.xml" ]]; then
  default_workspace="$(cd -- "$tool_dir/.." && pwd)"
elif [[ -f "$tool_dir/src/livox_pointcloud_bridge/package.xml" ]]; then
  default_workspace="$tool_dir"
else
  default_workspace="$HOME/my_ws/mid360s"
fi
capture_workspace="${MID360_WS:-$default_workspace}"
capture_ros_setup="${MID360_ROS_SETUP:-}"
if [[ -z "$capture_ros_setup" && -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  capture_ros_setup="/opt/ros/$ROS_DISTRO/setup.bash"
fi
if [[ -z "$capture_ros_setup" ]]; then
  for candidate in jazzy humble iron; do
    if [[ -f "/opt/ros/$candidate/setup.bash" ]]; then
      capture_ros_setup="/opt/ros/$candidate/setup.bash"
      break
    fi
  done
fi
if [[ ! -f "$capture_ros_setup" ]]; then
  printf '%s\n' 'ERROR: ROS 2 is required. Set MID360_ROS_SETUP to its setup.bash file.' >&2
  exit 1
fi
source "$capture_ros_setup"
if ! /usr/bin/python3 -c 'from PyQt5 import QtWidgets' 2>/dev/null; then
  printf '%s\n' 'ERROR: PyQt5 is missing. Install the Ubuntu package python3-pyqt5.' >&2
  exit 1
fi
if [[ -f "$capture_workspace/install/local_setup.bash" ]]; then
  source "$capture_workspace/install/local_setup.bash"
fi
native_prefix="$capture_workspace/.deps/native/$(uname -m)"
if [[ -d "$native_prefix/lib" ]]; then
  export LD_LIBRARY_PATH="$native_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export PYTHONUNBUFFERED=1
exec /usr/bin/python3 "$tool_dir/capture_gui.py" --workspace "$capture_workspace" "$@"
