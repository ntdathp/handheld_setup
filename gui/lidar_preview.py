"""Own just the optional LiDAR/bridge process used by camera preview."""
import datetime
import ipaddress
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from capture_static_calib import check_lidar_network, sdk_startup_error, stop_process


class PreviewLidar:
    def __init__(self, config):
        from ament_index_python.packages import get_package_prefix
        for package in ("livox_ros_driver2", "livox_pointcloud_bridge"):
            get_package_prefix(package)
        if config.trace_bind and not shutil.which("strace"):
            raise RuntimeError("Install strace or disable bind tracing in Settings")
        workspace = Path(config.workspace)
        network = json.loads((workspace / "src/livox_ros_driver2/config/MID360s_config.json").read_text())
        network["lidar_configs"][0]["ip"] = str(ipaddress.IPv4Address(config.lidar_ip))
        network = check_lidar_network(network, config.host_ip or None)
        logs = Path(config.output_root).parent / "capture_logs" / datetime.datetime.now().strftime("overlay_%Y%m%d_%H%M%S_%f")
        logs.mkdir(parents=True, exist_ok=False)
        runtime = logs / "lidar_runtime.json"
        runtime.write_text(json.dumps(network, indent=2) + "\n")
        self.log_path = logs / "lidar.log"
        self.log_file = self.log_path.open("wb")
        self.offset = 0
        self.started = time.monotonic()
        env = os.environ.copy()
        env["ROS_LOG_DIR"] = str(logs / "ros")
        try:
            self.process = subprocess.Popen([
                "ros2", "launch", str(Path(__file__).with_name("static_calib.launch.py")),
                "lidar_only:=true", f"lidar_config:={runtime}",
                f"camera_info:={workspace / 'src/livox_pointcloud_bridge/config/flir_raw_fisheye.yaml'}",
                f"trace_bind:={str(config.trace_bind).lower()}",
            ], stdout=self.log_file, stderr=subprocess.STDOUT, start_new_session=True, env=env)
        except Exception:
            self.log_file.close()
            raise

    def poll(self):
        with self.log_path.open("rb") as stream:
            stream.seek(self.offset)
            text = stream.read(32000).decode(errors="replace")
            self.offset = stream.tell()
        failure = sdk_startup_error(text)
        if failure:
            raise RuntimeError(f"{failure}. See {self.log_path}")
        if self.process.poll() is not None:
            raise RuntimeError(f"LiDAR preview stopped. See {self.log_path}")

    def stop(self):
        try:
            stop_process(self.process)
        finally:
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.log_file.close()
