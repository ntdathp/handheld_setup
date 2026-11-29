#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$root/scripts/ros_env.sh"
jobs="${MID360_BUILD_JOBS:-2}"
camera=auto
dry_run=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --jobs) jobs="$2"; shift 2 ;;
    --camera) camera="$2"; shift 2 ;;
    --dry-run) dry_run=true; shift ;;
    --help) printf '%s\n' 'Usage: bash scripts/build_jetson.sh [--jobs 2] [--camera auto|system|source] [--dry-run]'; exit 0 ;;
    *) printf 'ERROR: Unknown argument: %s\n' "$1" >&2; exit 2 ;;
  esac
done
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || { printf '%s\n' 'ERROR: --jobs must be a positive integer.' >&2; exit 2; }
case "$camera" in auto|system|source) ;; *) printf '%s\n' 'ERROR: --camera must be auto, system or source.' >&2; exit 2 ;; esac
if [[ "$camera" == auto ]]; then
  if /usr/bin/python3 -c 'from ament_index_python.packages import get_package_prefix; get_package_prefix("spinnaker_camera_driver")' 2>/dev/null; then
    camera=system
  else
    camera=source
  fi
fi
targets=(livox_pointcloud_bridge)
if [[ "$camera" == source ]]; then targets+=(spinnaker_camera_driver); fi
printf 'Building for %s / ROS %s; camera=%s; parallel jobs=%s\n' "$(uname -m)" "$ROS_DISTRO" "$camera" "$jobs"
printf 'Workspace: %s\nNative SDK prefix: %s\n' "$root" "$MID360_NATIVE_PREFIX"
if $dry_run; then
  printf 'SDK source: %s\n' "$root/vendor/Livox-SDK2"
  printf 'Selected ROS targets:'; printf ' %s' "${targets[@]}"; printf '\n'
  printf '%s\n' 'The GUI loads the bundled ESP32 protocol directly; the optional standalone clock ROS node is not selected.'
  exit 0
fi
command -v colcon >/dev/null || { printf '%s\n' 'ERROR: Run install_jetson_dependencies.sh first.' >&2; exit 1; }
if [[ "$camera" == source ]]; then
  /usr/bin/python3 "$root/scripts/check_setup.py" --before-build --require-spinnaker-sdk
  rm -f "$root/src/flir_camera_driver/COLCON_IGNORE"
else
  /usr/bin/python3 -c 'from ament_index_python.packages import get_package_prefix; get_package_prefix("spinnaker_camera_driver")'
  printf '%s\n' 'Camera source is opt-in through scripts/build_jetson.sh --camera source.' > "$root/src/flir_camera_driver/COLCON_IGNORE"
fi
cmake -S "$root/vendor/Livox-SDK2" -B "$root/.deps/build/$(uname -m)/livox-sdk2" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$MID360_NATIVE_PREFIX"
cmake --build "$root/.deps/build/$(uname -m)/livox-sdk2" --parallel "$jobs"
cmake --install "$root/.deps/build/$(uname -m)/livox-sdk2"
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
export MAKEFLAGS="-j$jobs"
cd "$root"
colcon --log-base "$root/log" build --base-paths "$root/src" \
  --build-base "$root/build" --install-base "$root/install" \
  --metas "$root/scripts/capture.colcon.meta" --ignore-user-meta \
  --packages-up-to "${targets[@]}" --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  "-DLIVOX_LIDAR_SDK_LIBRARY=$MID360_NATIVE_PREFIX/lib/liblivox_lidar_sdk_shared.so" \
  "-DDISTRO_ROS=$ROS_DISTRO" "-DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH//:/;}"
source "$root/install/local_setup.bash"
/usr/bin/python3 "$root/scripts/check_setup.py"
printf '\n%s\n' 'BUILD COMPLETE. Test with: bash gui/run_capture_gui.sh --demo'
