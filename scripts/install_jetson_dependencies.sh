#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/ros_env.sh"
dry_run=false
if [[ "${1:-}" == --dry-run ]]; then dry_run=true; fi
packages=(build-essential cmake git pkg-config curl python3-colcon-common-extensions
  python3-rosdep python3-pyqt5 python3-yaml python3-pytest python3-numpy python3-distro python3-opencv python3-serial
  libapr1-dev libpcl-dev libusb-1.0-0-dev libyaml-cpp-dev libomp-dev ffmpeg strace
  "ros-$ROS_DISTRO-ament-cmake-auto" "ros-$ROS_DISTRO-ament-cmake-python"
  "ros-$ROS_DISTRO-ament-cmake-gtest" "ros-$ROS_DISTRO-rosidl-default-generators"
  "ros-$ROS_DISTRO-ament-lint-auto" "ros-$ROS_DISTRO-ament-lint-common"
  "ros-$ROS_DISTRO-ament-cmake-clang-format"
  "ros-$ROS_DISTRO-pcl-conversions" "ros-$ROS_DISTRO-cv-bridge"
  "ros-$ROS_DISTRO-rosbag2-py" "ros-$ROS_DISTRO-rosbag2-storage-default-plugins"
  "ros-$ROS_DISTRO-camera-info-manager" "ros-$ROS_DISTRO-diagnostic-updater"
  "ros-$ROS_DISTRO-image-transport")
if $dry_run; then
  printf 'ROS distribution: %s; architecture: %s\n' "$ROS_DISTRO" "$(uname -m)"
  printf 'sudo apt-get install'; printf ' %q' "${packages[@]}"; printf '\n'
  printf '%s\n' 'If available, the ROS repository camera-driver and MCAP packages are installed as well.'
  exit 0
fi
sudo apt-get update
for optional in "ros-$ROS_DISTRO-spinnaker-camera-driver" "ros-$ROS_DISTRO-rosbag2-storage-mcap"; do
  candidate="$(apt-cache policy "$optional" | awk '/Candidate:/ {print $2}')"
  if [[ -n "$candidate" && "$candidate" != '(none)' ]]; then
    packages+=("$optional")
  else
    printf 'Optional package unavailable for this platform: %s\n' "$optional"
  fi
done
sudo apt-get install -y "${packages[@]}"
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update --rosdistro "$ROS_DISTRO"
rosdep install --from-paths "$root/src/livox_ros_driver2" "$root/src/livox_pointcloud_bridge" \
  "$root/src/flir_camera_driver/flir_camera_msgs" "$root/src/flir_camera_driver/spinnaker_camera_driver" \
  --ignore-src --rosdistro "$ROS_DISTRO" -y
printf '%s\n' 'Dependency installation complete. Next: bash scripts/build_jetson.sh'
