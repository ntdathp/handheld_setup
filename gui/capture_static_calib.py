#!/usr/bin/env python3
"""Record one stationary scene without ESP32, PPS, or camera hardware triggers."""
import argparse
import collections
import datetime
import errno
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import sys
import time

import yaml


TOPICS = {
    "/camera/image_raw": "sensor_msgs/msg/Image",
    "/camera/camera_info": "sensor_msgs/msg/CameraInfo",
    "/livox/points": "sensor_msgs/msg/PointCloud2",
}


def default_workspace():
    """Resolve a sibling src/ tree after extracting or moving the workspace."""
    if os.environ.get("MID360_WS"):
        return Path(os.environ["MID360_WS"]).expanduser().resolve()
    tools = Path(__file__).resolve().parent
    for candidate in (tools.parent, tools, Path.home() / "my_ws/mid360s"):
        if (candidate / "src/livox_pointcloud_bridge/package.xml").is_file():
            return candidate.resolve()
    return (Path.home() / "my_ws/mid360s").resolve()


def select_lidar_host(config, interfaces, requested=None):
    """Choose an assigned address, without changing the computer's network."""
    effective = json.loads(json.dumps(config))
    host = effective["Mid360s"]["host_net_info"]
    if len(host) != 1:
        raise ValueError("This capture requires exactly one LiDAR host_net_info entry")
    lidar_ip = ipaddress.IPv4Address(effective["lidar_configs"][0]["ip"])
    addresses = {}
    for interface in interfaces:
        for address in interface.get("addr_info", []):
            if address.get("family") == "inet":
                local = ipaddress.IPv4Interface(f"{address['local']}/{address['prefixlen']}")
                if not local.ip.is_loopback and local.ip != lidar_ip:
                    addresses[str(local.ip)] = (interface["ifname"], local.network)
    chosen = requested or host[0]["host_ip"]
    ipaddress.IPv4Address(chosen)
    if chosen not in addresses:
        if requested:
            raise ValueError(f"The requested --host-ip {requested} is not assigned to this computer. "
                             f"Assigned IP addresses: {list(addresses)}")
        candidates = [ip for ip, (_, network) in addresses.items() if lidar_ip in network]
        if len(candidates) != 1:
            raise ValueError(f"The configured host IP ({chosen}) is not assigned to this computer; "
                             f"addresses on the LiDAR {lidar_ip} subnet: {candidates}. "
                             "Run ip -br -4 addr, check the Ethernet cable, "
                             "then set --host-ip to the computer's LiDAR-facing Ethernet address.")
        chosen = candidates[0]
    host[0]["host_ip"] = chosen
    return effective, addresses[chosen][0]


def lidar_bind_targets(config):
    host = config["Mid360s"]["host_net_info"][0]
    # SDK2 also binds debug point-cloud port 44332 and broadcast listeners.
    ports = {44332, 56000}
    ports.update(int(host[key]) for key in ("cmd_data_port", "push_msg_port", "point_data_port",
                                           "imu_data_port", "log_data_port") if host.get(key))
    return [("0.0.0.0", port) for port in sorted(ports)]


def port_owner(port):
    result = subprocess.run(["ss", "-H", "-lunp"], capture_output=True, text=True)
    return "\n".join(line for line in result.stdout.splitlines()
                     if re.search(rf":{port}\b", line))


def sdk_startup_error(text):
    markers = ("Init lds lidar fail!", "Failed to init livox lidar sdk")
    if not any(marker in text for marker in markers):
        return None
    details = [line for line in text.splitlines()
               if ("bind(" in line and "= -1" in line) or "strace:" in line]
    detail = "\n" + details[-1] if details else "; add --trace-bind to log the bind address, port and error"
    return "LiDAR SDK initialization failed" + detail


def check_lidar_network(config, requested=None):
    result = subprocess.run(["ip", "-j", "-4", "address", "show", "up"],
                            capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError("Cannot read the computer's IP addresses: " + result.stderr.strip())
    effective, interface = select_lidar_host(config, json.loads(result.stdout), requested)
    host = effective["Mid360s"]["host_net_info"][0]
    for ip, port in lidar_bind_targets(effective):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.bind((ip, port))
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                raise RuntimeError(f"UDP port {ip}:{port} is already in use. "
                                   "Close Livox Viewer or the previous LiDAR driver.\n" + port_owner(port)) from exc
            raise RuntimeError(f"Cannot bind UDP {ip}:{port}: {exc}") from exc
    print(f"LiDAR Ethernet: {interface}, host IP {host['host_ip']}", flush=True)
    return effective


def load_intrinsics(path):
    data = yaml.safe_load(Path(path).read_text())
    k, d = data["camera_matrix"]["data"], data["distortion_coefficients"]["data"]
    if (int(data["image_width"]) <= 0 or int(data["image_height"]) <= 0
            or len(k) != 9 or k[0] <= 0 or k[4] <= 0
            or not all(math.isfinite(float(v)) for v in [*k, *d])):
        raise ValueError("Invalid camera intrinsic calibration file")
    if data["distortion_model"] not in ("equidistant", "fisheye", "plumb_bob"):
        raise ValueError("Unsupported distortion_model in the intrinsic calibration file")
    return data


class StreamState:
    """Gate recording on real, recent messages with the expected calibration."""

    def __init__(self, intrinsic):
        self.intrinsic = intrinsic
        self.latest, self.received = {}, {}
        self.samples = collections.Counter()

    def observe(self, topic, msg, now):
        expected = (self.intrinsic["image_width"], self.intrinsic["image_height"])
        if topic in ("/camera/image_raw", "/camera/camera_info"):
            if (msg.width, msg.height) != expected:
                raise ValueError(f"Image/camera_info resolution is {msg.width}x{msg.height}, "
                                 f"but intrinsics require {expected[0]}x{expected[1]}. Check ROI/binning.")
        if topic == "/camera/image_raw":
            if not msg.step or len(msg.data) != msg.step * msg.height:
                raise ValueError("Image is empty or has incomplete pixel data")
        elif topic == "/camera/camera_info":
            pairs = [(msg.k, self.intrinsic["camera_matrix"]["data"]),
                     (msg.d, self.intrinsic["distortion_coefficients"]["data"])]
            if (msg.distortion_model != self.intrinsic["distortion_model"]
                    or any(len(a) != len(b) or any(not math.isclose(x, y, rel_tol=1e-7, abs_tol=1e-8)
                           for x, y in zip(a, b)) for a, b in pairs)):
                raise ValueError("The driver has not loaded the expected intrinsics. Check camerainfo_url.")
        elif topic == "/livox/points":
            if not msg.width * msg.height or not msg.data:
                return False
            names = {f.name for f in msg.fields}
            if not {"x", "y", "z", "intensity"} <= names:
                raise ValueError("PointCloud2 is missing x/y/z/intensity fields")
            if not msg.row_step or len(msg.data) != msg.row_step * msg.height:
                raise ValueError("PointCloud2 has incomplete point data")
        self.latest[topic], self.received[topic] = msg, now
        self.samples[topic] += 1
        return True

    def ready(self, now):
        return (all(topic in self.received and now - self.received[topic] < 1.0 for topic in TOPICS)
                and self.samples["/camera/image_raw"] >= 5
                and self.samples["/livox/points"] >= 5)

    def stale(self, now):
        return [t for t in TOPICS if t not in self.received or now - self.received[t] > 2.0]


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    # Allow ROS launch to finish its own SIGINT/SIGTERM/SIGKILL sequence first.
    for sig, seconds in ((signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=seconds)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def record(args, intrinsic):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    import rosbag2_py
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2

    output = args.output
    logs = output.parent.parent / "capture_logs" / output.name
    logs.mkdir(parents=True, exist_ok=False)
    runtime_lidar_config = logs / "lidar_runtime.json"
    runtime_lidar_config.write_text(json.dumps(args.effective_lidar_config, indent=2) + "\n")
    os.environ["ROS_LOG_DIR"] = str(logs / "ros")
    state, counts = StreamState(intrinsic), collections.Counter()
    writer = process = node = None
    callback_error = None
    successful = False
    rclpy.init(args=[])
    driver_log = (logs / "drivers.log").open("w")

    def message(topic, msg):
        nonlocal callback_error
        try:
            if state.observe(topic, msg, time.monotonic()) and writer is not None:
                writer.write(topic, serialize_message(msg), time.time_ns())
                counts[topic] += 1
        except Exception as exc:
            callback_error = exc

    def tick():
        rclpy.spin_once(node, timeout_sec=0.05)
        if callback_error:
            raise callback_error
        if process is not None and process.poll() is not None:
            raise RuntimeError(f"The driver stopped. See {logs / 'drivers.log'}")
        driver_log.flush()
        text = (logs / "drivers.log").read_text(errors="replace")
        failure = sdk_startup_error(text)
        if failure:
            raise RuntimeError(f"{failure}. See {logs / 'drivers.log'}")

    try:
        node = rclpy.create_node("static_calib_recorder")
        # Refuse to share these topics with a previously running acquisition.
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        active = [t for t in [*TOPICS, "/livox/lidar"] if node.count_publishers(t)]
        if active:
            raise RuntimeError(f"Stop the drivers or synchronization nodes publishing these topics first: {active}")
        # The FLIR publisher is reliable. Best-effort delivery loses fragments
        # of the full-resolution images even when the USB driver drops none.
        camera_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        subscriptions = [node.create_subscription(
            cls, topic, lambda msg, t=topic: message(t, msg),
            camera_qos if topic.startswith("/camera/") else qos_profile_sensor_data,
        ) for cls, topic in [(Image, "/camera/image_raw"),
                            (CameraInfo, "/camera/camera_info"), (PointCloud2, "/livox/points")]]
        cmd = ["ros2", "launch", str(Path(__file__).with_name("static_calib.launch.py")),
               f"camera_serial:={args.camera_serial}", f"camera_info:={args.camera_info}",
               f"lidar_config:={runtime_lidar_config}", f"exposure_us:={args.exposure_us}",
               f"gain_db:={args.gain_db}", f"trace_bind:={str(args.trace_bind).lower()}"]
        process = subprocess.Popen(cmd, stdout=driver_log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        print(f"Waiting for LiDAR + FLIR streams (up to {args.timeout:g}s)...", flush=True)
        deadline = time.monotonic() + args.timeout
        while not state.ready(time.monotonic()):
            tick()
            if time.monotonic() > deadline:
                missing = [t for t in TOPICS if t not in state.latest]
                raise RuntimeError(f"Required data is missing: {missing or dict(state.samples)}. "
                                   f"See {logs / 'drivers.log'}")
        print("Image, intrinsics and point cloud are ready. KEEP THE SENSOR RIG AND SCENE STATIONARY.")
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            tick()
        if not state.ready(time.monotonic()):
            raise RuntimeError("Input streams became unstable before recording")
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(output), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("cdr", "cdr"))
        for i, (topic, msg_type) in enumerate(TOPICS.items(), 1):
            writer.create_topic(rosbag2_py.TopicMetadata(
                id=i, name=topic, type=msg_type, serialization_format="cdr"))
        first_image = state.latest["/camera/image_raw"]
        for topic, msg in list(state.latest.items()):
            writer.write(topic, serialize_message(msg), time.time_ns())
            counts[topic] += 1
        print(f"Recording {args.duration:g} seconds -> {output}", flush=True)
        start = time.monotonic()
        while time.monotonic() - start < args.duration:
            tick()
            if state.stale(time.monotonic()):
                raise RuntimeError(f"Input streams stopped: {state.stale(time.monotonic())}")
        writer.close()
        writer = None
        metadata = rosbag2_py.Info().read_metadata(str(output), "mcap")
        saved = {t.topic_metadata.name: t.message_count for t in metadata.topics_with_message_count}
        if any(saved.get(t, 0) != counts[t] or saved[t] < 1 for t in TOPICS):
            raise RuntimeError(f"Bag message count mismatch: {saved}, expected: {dict(counts)}")
        if (counts["/camera/image_raw"] < args.duration * 3
                or counts["/livox/points"] < args.duration * 5):
            raise RuntimeError(f"Image or point-cloud rate is too low: {dict(counts)}")
        try:
            import cv2
            from cv_bridge import CvBridge
            preview = CvBridge().imgmsg_to_cv2(first_image, desired_encoding="bgr8")
            if not cv2.imwrite(str(output / "camera_preview.jpg"), preview):
                raise RuntimeError("Cannot save the camera preview image")
        except Exception as exc:
            print(f"Cannot create the preview (recorded bag is intact): {exc}")
        successful = True
        print(f"CAPTURE COMPLETE: {output}\nMessages: {saved}", flush=True)
        return 0
    finally:
        if writer is not None:
            try:
                writer.close()
            except Exception as exc:
                print(f"Error closing the bag: {exc}", file=sys.stderr)
        stop_process(process)
        driver_log.close()
        summary = {"complete": successful, "hardware_synchronized": False,
                   "mode": "stationary_extrinsic_calibration", "bag": str(output),
                   "duration_requested_seconds": args.duration, "messages": dict(counts),
                   "camera_serial": args.camera_serial, "intrinsic_file": str(args.camera_info),
                   "lidar_config": str(args.lidar_config),
                   "runtime_lidar_config": str(runtime_lidar_config),
                   "driver_log": str(logs / "drivers.log")}
        (logs / "capture_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if not successful:
            print(f"CAPTURE FAILED. Log: {logs / 'drivers.log'}", file=sys.stderr)
            lines = (logs / "drivers.log").read_text(errors="replace").splitlines()
            print("\n".join(lines[-25:]), file=sys.stderr)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=default_workspace())
    parser.add_argument("--camera-serial", default="25465415")
    parser.add_argument("--camera-info", type=Path)
    parser.add_argument("--lidar-config", type=Path)
    parser.add_argument("--host-ip", help="Computer's LiDAR-facing Ethernet IP address")
    parser.add_argument("--lidar-ip", help="Actual LiDAR IP address, overriding the configuration")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--timeout", type=float, default=40.0)
    parser.add_argument("--exposure-us", type=float, default=10000.0)
    parser.add_argument("--gain-db", type=float, default=12.0)
    parser.add_argument("--trace-bind", action="store_true", help="Log SDK socket bind errors with strace")
    parser.add_argument("--check", action="store_true", help="Validate setup without accessing devices")
    args = parser.parse_args(argv)
    args.workspace = args.workspace.expanduser().resolve()
    args.camera_info = (args.camera_info or args.workspace /
                        "src/livox_pointcloud_bridge/config/flir_raw_fisheye.yaml").expanduser().resolve()
    args.lidar_config = (args.lidar_config or args.workspace /
                         "src/livox_ros_driver2/config/MID360s_config.json").expanduser().resolve()
    scene = "scene_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    args.output = (args.output or args.workspace / "data/extrinsic/bags" / scene).expanduser().resolve()
    if not 10 <= args.duration <= 120 or not 1 <= args.timeout <= 120:
        parser.error("duration: 10..120s; timeout: 1..120s")
    if not 10 <= args.exposure_us <= 90000 or not 0 <= args.gain_db <= 30:
        parser.error("exposure-us: 10..90000; gain-db: 0..30")
    intrinsic = load_intrinsics(args.camera_info)
    config = json.loads(args.lidar_config.read_text())
    if args.trace_bind and not shutil.which("strace"):
        raise RuntimeError("strace is required when --trace-bind is enabled")
    if args.lidar_ip:
        config["lidar_configs"][0]["ip"] = str(ipaddress.IPv4Address(args.lidar_ip))
    if args.output.exists():
        raise ValueError(f"Refusing to overwrite an existing directory: {args.output}")
    for name in ["livox_ros_driver2", "livox_pointcloud_bridge", "spinnaker_camera_driver"]:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix(name)
    import rosbag2_py
    if "mcap" not in rosbag2_py.get_registered_writers():
        raise RuntimeError("rosbag2_storage_mcap is not installed")
    if args.check and args.host_ip:
        config["Mid360s"]["host_net_info"][0]["host_ip"] = str(ipaddress.IPv4Address(args.host_ip))
    if not args.check:
        config = check_lidar_network(config, args.host_ip)
    args.effective_lidar_config = config
    print(f"FLIR serial: {args.camera_serial}; {intrinsic['image_width']}x{intrinsic['image_height']}; "
          f"model: {intrinsic['distortion_model']}")
    print(f"LiDAR host/LiDAR IP: {config['Mid360s']['host_net_info'][0]['host_ip']} / "
          f"{config['lidar_configs'][0]['ip']}")
    if args.check:
        print("OFFLINE CHECK PASSED. Device connectivity and recording have not been tested.")
        return 0
    return record(args, intrinsic)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
