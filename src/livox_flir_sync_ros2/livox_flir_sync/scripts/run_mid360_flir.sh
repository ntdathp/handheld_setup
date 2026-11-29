#!/usr/bin/env bash
# Run with the local PySpin environment and the matching native Spinnaker SDK.
set -euo pipefail
MID360_WS="${MID360_WS:-/home/ntd/my_ws/mid360s}"
MID360_CAMERA_ENV="${MID360_CAMERA_ENV:-/home/ntd/miniconda3/envs/horizon_sync}"
if [[ ! -x "$MID360_CAMERA_ENV/bin/python" ]]; then
  echo "Missing camera Python environment: $MID360_CAMERA_ENV" >&2
  exit 1
fi
set +u
source /opt/ros/jazzy/setup.bash
# Source only this workspace, avoiding the Horizon driver overlay.
source "$MID360_WS/install/local_setup.bash"
set -u
export PATH="$MID360_CAMERA_ENV/bin:$PATH"
export LD_LIBRARY_PATH="/opt/spinnaker/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
# colcon's executable uses system Python. Make PySpin and its Python dependencies visible.
MID360_SITE="$($MID360_CAMERA_ENV/bin/python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$MID360_SITE"
python3 -c 'import PySpin, rclpy, serial; from livox_ros_driver2.msg import CustomMsg'
exec ros2 launch livox_flir_sync hardware_sync.launch.py "$@"
