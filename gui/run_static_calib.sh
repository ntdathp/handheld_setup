#!/usr/bin/env bash
set -eo pipefail
STATIC_CALIB_TOOLS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$STATIC_CALIB_TOOLS/../src/livox_pointcloud_bridge/package.xml" ]]; then
  default_workspace="$(cd -- "$STATIC_CALIB_TOOLS/.." && pwd)"
elif [[ -f "$STATIC_CALIB_TOOLS/src/livox_pointcloud_bridge/package.xml" ]]; then
  default_workspace="$STATIC_CALIB_TOOLS"
else
  default_workspace="$HOME/my_ws/mid360s"
fi
MID360_WS="${MID360_WS:-$default_workspace}"
# Address confirmed by the connected LiDAR and its SDK discovery log.
MID360_LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.107}"
capture_ros_setup="${MID360_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
if [[ ! -f "$capture_ros_setup" && -f /opt/ros/jazzy/setup.bash ]]; then
  capture_ros_setup=/opt/ros/jazzy/setup.bash
fi
source "$capture_ros_setup"
if [[ ! -f "$MID360_WS/install/local_setup.bash" ]]; then
  printf 'ERROR: Build the ROS workspace first: %s\n' "$MID360_WS" >&2
  exit 1
fi
source "$MID360_WS/install/local_setup.bash"
native_prefix="$MID360_WS/.deps/native/$(uname -m)"
if [[ -d "$native_prefix/lib" ]]; then
  export LD_LIBRARY_PATH="$native_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export PYTHONUNBUFFERED=1
exec python3 "$STATIC_CALIB_TOOLS/capture_static_calib.py" --workspace "$MID360_WS" --lidar-ip "$MID360_LIDAR_IP" "$@"
