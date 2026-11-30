#!/usr/bin/env python3
"""Check native capture dependencies without opening sensors or starting DDS."""
import argparse
import importlib
import os
from pathlib import Path
import platform
import re
import struct
import subprocess
import sys


ROOT = Path(__file__).resolve().parent.parent


def elf_machine(path):
    with Path(path).open("rb") as stream:
        header = stream.read(20)
    if header[:4] != b"\x7fELF":
        raise ValueError(f"Not an ELF shared library: {path}")
    return struct.unpack("<H" if header[5] == 1 else ">H", header[18:20])[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--before-build", action="store_true")
    parser.add_argument("--require-spinnaker-sdk", action="store_true")
    args = parser.parse_args()
    failures = []
    print(f"Workspace: {ROOT}\nPlatform: {platform.machine()} / Python {platform.python_version()} / ROS {os.environ.get('ROS_DISTRO', 'not sourced')}")
    for name in ["PyQt5.QtWidgets", "yaml", "numpy", "cv2", "cv_bridge", "serial", "rclpy", "sensor_msgs.msg", "rosbag2_py", "ament_index_python"]:
        try:
            importlib.import_module(name)
            print(f"OK: {name}")
        except ImportError as error:
            failures.append(str(error))
    protocol = ROOT / "src/livox_flir_sync_ros2/livox_flir_sync/livox_flir_sync/protocol.py"
    if not protocol.is_file():
        failures.append(f"The GUI clock controller requires the bundled ESP32 protocol: {protocol}")
    if args.require_spinnaker_sdk:
        prefixes = [Path(os.environ.get("SPINNAKER_ROOT_DIR", "/usr")), Path("/usr/local")]
        headers = [p / sub / "Spinnaker.h" for p in prefixes for sub in ("include", "include/spinnaker")]
        libraries = [p / sub / "libSpinnaker.so" for p in prefixes for sub in ("lib", "lib/aarch64-linux-gnu", "lib/x86_64-linux-gnu")]
        header = next((p for p in headers if p.exists()), None)
        library = next((p for p in libraries if p.exists()), None)
        if not header or not library:
            failures.append("Install the native ARM64 Spinnaker SDK from Teledyne FLIR before building the camera from source, or install the ROS camera-driver package. SPINNAKER_ROOT_DIR can select a custom SDK prefix.")
        else:
            expected = {"aarch64": 183, "x86_64": 62}.get(platform.machine())
            if expected and elf_machine(library) != expected:
                failures.append(f"Spinnaker library has the wrong CPU architecture: {library}")
            print(f"Spinnaker SDK: {header}, {library}")
    if not args.before_build:
        try:
            from flir_camera_msgs.msg import ImageMetaData
            fields = ImageMetaData.get_fields_and_field_types()
            required = {"camera_frame_id", "acquisition_id", "camera_latch_ns", "host_latch_before_ns", "host_latch_after_ns", "trigger_delay_us"}
            if not required.issubset(fields):
                failures.append("Rebuild the bundled FLIR driver/messages with --camera source; hardware trigger mapping requires clock-latch metadata")
        except ImportError as error:
            failures.append(str(error))
        from ament_index_python.packages import get_package_prefix
        for name in ("livox_ros_driver2", "livox_pointcloud_bridge", "spinnaker_camera_driver"):
            try:
                print(f"OK: {name}: {get_package_prefix(name)}")
            except Exception as error:
                failures.append(str(error))
        sdk = ROOT / ".deps/native" / platform.machine() / "lib/liblivox_lidar_sdk_shared.so"
        expected = {"aarch64": 183, "x86_64": 62}.get(platform.machine())
        if not sdk.exists():
            failures.append(f"Build the bundled Livox SDK first: {sdk}")
        elif expected and elf_machine(sdk) != expected:
            failures.append(f"Livox SDK has the wrong CPU architecture: {sdk}")
        else:
            print(f"OK: native Livox SDK: {sdk}")
            symbols = subprocess.run(["nm", "-D", "--defined-only", str(sdk)], capture_output=True, text=True)
            public = {line.split()[-1] for line in symbols.stdout.splitlines() if line.split()}
            header = (ROOT / "vendor/Livox-SDK2/include/livox_lidar_api.h").read_text()
            api = set(re.findall(r"^\s*(?:void|bool|uint\d+_t|int\d+_t|livox_status|LivoxStatus|int)\s+(\w+)\s*\(", header, re.M))
            if symbols.returncode or api - public or any(name.startswith("_Z") for name in public):
                failures.append("Rebuild the bundled Livox SDK: its public C API must be available and bundled C++ logger symbols must stay private")
            else:
                print(f"OK: Livox SDK C API isolation ({len(api)} functions)")
    if failures:
        for failure in failures:
            print("ERROR:", failure, file=sys.stderr)
        return 1
    print("SETUP CHECK PASSED. Hardware connectivity was not tested.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
