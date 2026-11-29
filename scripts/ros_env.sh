#!/usr/bin/env bash
# Source the selected ROS underlay and this workspace's native SDK paths.
mid360_script_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export MID360_WS="${MID360_WS:-$mid360_script_root}"
mid360_ros_setup="${MID360_ROS_SETUP:-}"
if [[ -z "$mid360_ros_setup" && -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  mid360_ros_setup="/opt/ros/$ROS_DISTRO/setup.bash"
fi
if [[ -z "$mid360_ros_setup" ]]; then
  for mid360_candidate in humble jazzy; do
    if [[ -f "/opt/ros/$mid360_candidate/setup.bash" ]]; then
      mid360_ros_setup="/opt/ros/$mid360_candidate/setup.bash"
      break
    fi
  done
fi
if [[ ! -f "$mid360_ros_setup" ]]; then
  printf '%s\n' 'ERROR: Install ROS 2 Humble on the Ubuntu 22.04 Jetson first, or set MID360_ROS_SETUP.' >&2
  return 1
fi
source "$mid360_ros_setup"
export MID360_NATIVE_PREFIX="$MID360_WS/.deps/native/$(uname -m)"
export CMAKE_PREFIX_PATH="$MID360_NATIVE_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$MID360_NATIVE_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
