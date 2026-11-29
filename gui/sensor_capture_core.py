"""Sensor lifecycle, receive-rate monitoring, and serialized ROS bag recording.

The worker owns the ROS executor, recorder and child launch process. Qt only
receives status dictionaries and throttled JPEG previews, never raw images.
"""
import collections
import dataclasses
import datetime
import fcntl
import gc
import json
import math
import os
from pathlib import Path
import queue
import shutil
import signal
import struct
import subprocess
import threading
import time
import uuid

from capture_static_calib import check_lidar_network, default_workspace, load_intrinsics, sdk_startup_error, stop_process
from bag_files import CREATOR, delete_confirmed_bag, find_latest_bag, rename_closed_bag
from capture_health import TimeLockGate, serialized_stamp, replace_serialized_stamp


TOPICS = {
    "/livox/points": "sensor_msgs/msg/PointCloud2",
    "/camera/image_raw": "sensor_msgs/msg/Image",
    "/livox/imu": "sensor_msgs/msg/Imu",
    "/camera/camera_info": "sensor_msgs/msg/CameraInfo",
}
RATE_TOPICS = ("/livox/points", "/camera/image_raw", "/livox/imu")
SYNC_TOPICS = {"/sync/pps": "sensor_msgs/msg/TimeReference",
               "/sync/trigger": "sensor_msgs/msg/TimeReference",
               "/sync/status": "std_msgs/msg/String",
               "/camera/meta": "flir_camera_msgs/msg/ImageMetaData",
               "/sync/camera": "std_msgs/msg/String",
               "/livox/diagnostics": "std_msgs/msg/String"}


@dataclasses.dataclass
class CaptureConfig:
    workspace: str = dataclasses.field(default_factory=lambda: str(default_workspace()))
    output_root: str = ""
    host_ip: str = "192.168.1.200"
    lidar_ip: str = "192.168.1.107"
    camera_serial: str = "25465415"
    esp32_port: str = "/dev/ttyUSB0"
    exposure_us: float = 10000.0
    gain_db: float = 12.0
    trace_bind: bool = False
    overlay_enabled: bool = False
    overlay_near_m: float = .5
    overlay_far_m: float = 10.0

    def normalized(self):
        result = dataclasses.replace(self)
        result.workspace = str(Path(result.workspace).expanduser().resolve())
        result.output_root = str(Path(result.output_root or Path(result.workspace) / "data/bags").expanduser().resolve())
        result.host_ip = result.host_ip.strip()
        result.lidar_ip = result.lidar_ip.strip()
        result.camera_serial = result.camera_serial.strip()
        result.esp32_port = result.esp32_port.strip()
        if not 10 <= result.exposure_us <= 90000 or not 0 <= result.gain_db <= 30:
            raise ValueError("Exposure must be 10–90000 microseconds and gain must be 0–30 dB")
        if not result.camera_serial:
            raise ValueError("Enter the FLIR camera serial number")
        if not result.esp32_port:
            raise ValueError("Enter the ESP32 USB port")
        if not .1 <= result.overlay_near_m < result.overlay_far_m <= 300:
            raise ValueError("LiDAR overlay range must satisfy 0.1 ≤ Near < Far ≤ 300 metres")
        return result


class ReceiveRates:
    def __init__(self, window=5.0, stale_after=2.0):
        self.window, self.stale_after = window, stale_after
        self.samples = {topic: collections.deque(maxlen=5000) for topic in TOPICS}
        self.counts = collections.Counter()

    def observe(self, topic, now):
        self.samples[topic].append(now)
        self.counts[topic] += 1

    def snapshot(self, now):
        output = {}
        for topic, samples in self.samples.items():
            while samples and samples[0] < now - self.window:
                samples.popleft()
            age = now - samples[-1] if samples else None
            fresh = age is not None and age <= self.stale_after
            span = samples[-1] - samples[0] if len(samples) > 1 else 0
            hz = (len(samples) - 1) / span if fresh and span > 0 else 0.0
            output[topic] = dict(hz=hz, fresh=fresh, age=age, count=self.counts[topic])
        return output


class BagSession:
    """Single-threaded writer; closes before the sensor launch is stopped."""
    def __init__(self, root, demo=False, config=None, sync_info=None):
        import rosbag2_py
        self.api = rosbag2_py
        root = Path(root).expanduser().resolve()
        root.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(root).free < 256 * 1024**2:
            raise RuntimeError("Less than 256 MiB is available in the recording folder")
        now = datetime.datetime.now()
        self.stamp = now.strftime("%Y-%m-%d_%H-%M-%S")
        name = ("demo_" if demo else "capture_") + self.stamp + now.strftime("__recording_%f")
        self.path = root / name
        self.storage = "mcap" if "mcap" in rosbag2_py.get_registered_writers() else "sqlite3"
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=str(self.path), storage_id=self.storage),
                         rosbag2_py.ConverterOptions("cdr", "cdr"))
        self.lock = (self.path / ".capture_gui.lock").open("a+b")
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.session_id = uuid.uuid4().hex
        self.start_ns = time.time_ns()
        self.summary = dict(creator=CREATOR, session_id=self.session_id, status="recording",
                            start_time_ns=self.start_ns, complete=False, simulated=demo,
                            hardware_synchronized=False, bag=str(self.path))
        self.topics = dict(TOPICS)
        if sync_info and not demo:
            self.topics.update(SYNC_TOPICS)
            self.summary.update(hardware_triggered=True, sync=dict(sync_info),
                                gps_lock_verified=False, camera_timestamp_remapped=False)
        (self.path / "capture_summary.json").write_text(json.dumps(self.summary, indent=2) + "\n")
        for index, (topic, kind) in enumerate(self.topics.items(), 1):
            kwargs = dict(name=topic, type=kind, serialization_format="cdr")
            try:
                metadata = rosbag2_py.TopicMetadata(id=index, **kwargs)
            except TypeError:  # ROS distributions before the mandatory topic ID.
                metadata = rosbag2_py.TopicMetadata(**kwargs)
            self.writer.create_topic(metadata)
        self.counts = collections.Counter()
        self.bytes = 0
        self.started = time.monotonic()
        self.last_timestamp = self.start_ns - 1
        self.demo, self.config = demo, config or {}
        self.closed = False

    def write(self, topic, payload, timestamp=None):
        if self.closed:
            raise RuntimeError("The bag is already closed")
        timestamp = max(timestamp or time.time_ns(), self.last_timestamp + 1)
        self.writer.write(topic, payload, timestamp)
        self.last_timestamp = timestamp
        self.counts[topic] += 1
        self.bytes += len(payload)

    def close(self, reason="user_stop", complete=True):
        if self.closed:
            return self.summary
        self.closed = True
        writer, self.writer = self.writer, None
        elapsed = time.monotonic() - self.started
        try:
            try:
                if hasattr(writer, "close"):
                    writer.close()
            finally:
                del writer
                gc.collect()  # Older ROS writers finalize metadata on destruction.
            metadata = self.api.Info().read_metadata(str(self.path), self.storage)
            saved = {entry.topic_metadata.name: entry.message_count
                     for entry in metadata.topics_with_message_count}
            duration = metadata.duration
            duration_seconds = (duration.nanoseconds / 1e9 if hasattr(duration, "nanoseconds") else
                                duration.total_seconds() if hasattr(duration, "total_seconds") else elapsed)
            duration_seconds = max(0.0, float(duration_seconds))
            self.path = rename_closed_bag(self.path, self.stamp, duration_seconds)
            counts_match = all(saved.get(topic, 0) == self.counts[topic] for topic in self.topics)
            populated = all(saved.get(topic, 0) > 0 for topic in self.topics)
            file_bytes = sum(f.stat().st_size for f in self.path.iterdir() if f.suffix in (".mcap", ".db3"))
            valid = bool(complete and counts_match and populated)
            self.summary.update(complete=valid, status="complete" if valid else "partial",
                                stop_reason=reason, storage_id=self.storage,
                                duration_seconds=duration_seconds, recording_elapsed_seconds=elapsed,
                                file_size_bytes=file_bytes, messages=saved, expected_messages=dict(self.counts),
                                end_time_ns=time.time_ns(), settings=self.config, bag=str(self.path))
            (self.path / "capture_summary.json").write_text(json.dumps(self.summary, indent=2) + "\n")
            if not counts_match:
                raise RuntimeError(f"Saved bag message counts do not match: {self.path}")
            return self.summary
        except Exception as error:
            self.summary.update(complete=False, status="partial", stop_reason=str(error), bag=str(self.path))
            try:
                (self.path / "capture_summary.json").write_text(json.dumps(self.summary, indent=2) + "\n")
            except OSError:
                pass
            raise
        finally:
            self.lock.close()


class DemoSource:
    """Small synthetic ROS messages for laptop UI/recorder testing, with no DDS."""
    def __init__(self, intrinsic):
        from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField
        self.periods = {"/livox/points": .1, "/camera/image_raw": .1,
                        "/livox/imu": .005, "/camera/camera_info": .1}
        self.due = {topic: time.monotonic() for topic in TOPICS}
        self.intrinsic = json.loads(json.dumps(intrinsic))
        sx, sy = 320 / intrinsic["image_width"], 240 / intrinsic["image_height"]
        self.intrinsic.update(image_width=320, image_height=240)
        k = self.intrinsic["camera_matrix"]["data"]
        for i in (0, 1, 2):
            k[i] *= sx
        for i in (3, 4, 5):
            k[i] *= sy
        image = Image(width=320, height=240, encoding="mono8", step=320,
                      data=bytes(210 if (x // 24 + y // 24) % 2 else 35
                                 for y in range(240) for x in range(320)))
        image.header.frame_id = "camera_optical_frame"
        info = CameraInfo(width=320, height=240, distortion_model=intrinsic["distortion_model"],
                          k=k, d=intrinsic["distortion_coefficients"]["data"])
        info.header.frame_id = "camera_optical_frame"
        points = b"".join(struct.pack("<ffff", (col - 5.5) / 7 * z, (row - 3.5) / 5 * z, z, float(row * 12 + col))
                          for row in range(8) for col in range(12) for z in [.6 + (row + col) * .45])
        cloud = PointCloud2(height=1, width=96, point_step=16, row_step=96 * 16,
                            fields=[PointField(name=name, offset=i * 4, datatype=7, count=1)
                                    for i, name in enumerate(("x", "y", "z", "intensity"))],
                            data=points, is_dense=True)
        cloud.header.frame_id = "livox_frame"
        imu = Imu()
        imu.header.frame_id = "livox_frame"
        imu.orientation_covariance[0] = -1.0
        imu.linear_acceleration.z = 9.81
        self.messages = {"/livox/points": cloud, "/camera/image_raw": image,
                         "/livox/imu": imu, "/camera/camera_info": info}
        from rclpy.serialization import serialize_message
        for message in self.messages.values():
            serialize_message(message)
        self.due = {topic: time.monotonic() for topic in TOPICS}

    def tick(self, callback):
        from rclpy.serialization import serialize_message
        now = time.monotonic()
        for topic, period in self.periods.items():
            emitted = 0
            while self.due[topic] <= now and emitted < 20:
                message = self.messages[topic]
                ns = time.time_ns()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 10**9)
                callback(topic, serialize_message(message))
                self.due[topic] += period
                emitted += 1
            if self.due[topic] < now - .1:
                self.due[topic] = now + period


class CaptureEngine(threading.Thread):
    def __init__(self, emit, demo=False):
        super().__init__(name="sensor-capture-worker", daemon=False)
        self.emit = emit
        self.demo = demo
        self.commands = queue.Queue()
        self.state = "stopped"
        self.mode = "sensors"
        self.rates = ReceiveRates()
        self.latest = {}
        self.config = CaptureConfig()
        self.process = self.writer = self.generator = None
        self.node = self.context = self.executor = None
        self.log_file = None
        self.log_path = None
        self.log_offset = 0
        self.info_valid = False
        self.info_error = ""
        self.recording_state = "idle"
        self.last_bag = ""
        self.last_summary = None
        self.selected_root = ""
        self.last_bag_info = None
        self.deleting = False
        self.error = ""
        self.exit_requested = False
        self._last_snapshot = self._last_disk_check = self._last_log_check = 0
        self.preview_enabled = False
        self._last_preview = self._preview_count = 0
        self.camera_settings = None
        self.camera_parameter_client = None
        self.camera_update = None
        self.auto_tune = None
        self.overlay_projector = None
        self.overlay_lidar = None
        self.overlay_error = ""
        self.cloud_history = collections.deque(maxlen=8)
        self._last_overlay_poll = 0
        self.sync_clock = None
        self.sync_status = dict(state="stopped", healthy=False, stop_acknowledged=False)
        self.pending_launch = None
        self.camera_startup_log = ""
        self.log_buffer = ""
        self.time_lock = TimeLockGate()
        self.camera_mapper = None
        self.camera_pending = {}
        self.imu_monitor = None
        self.ingress = None
        self.ros_stop = threading.Event()
        self.ros_thread = None
        self.ros_error = None
        self._recording_cutoff_ns = None
        self._recording_finalizing = False
        self._recording_stop_error = ""
        self._recording_excluded = collections.Counter()

    def submit(self, command, value=None):
        self.commands.put((command, value))

    def log(self, text):
        self.emit("log", str(text))

    def _snapshot(self):
        now = time.monotonic()
        rates = self.rates.snapshot(now)
        camera_ready = self.info_valid and all(rates[t]["fresh"] and rates[t]["count"] >= 2
                                              for t in ("/camera/image_raw", "/camera/camera_info"))
        ready = (self.mode == "sensors" and self.info_valid
                 and all(rates[t]["fresh"] and rates[t]["count"] >= 2 for t in TOPICS))
        sync = self.sync_clock.snapshot() if self.sync_clock else dict(self.sync_status)
        if self.sync_clock:
            ready = ready and sync["healthy"] and bool(self.latest.get("/camera/meta"))
        lock = self.time_lock.snapshot()
        mapping = self.camera_mapper.snapshot() if self.camera_mapper else dict(ready=False)
        if self.sync_clock and not self.demo:
            ready = ready and lock["time_lock_verified"] and mapping["ready"]
        writer = self.writer
        return dict(time_lock=lock, camera_mapping=mapping,
                    imu_integrity=self.imu_monitor.snapshot() if self.imu_monitor else {},
                    ingress=self.ingress.snapshot() if self.ingress else {},
                    state=self.state, mode=self.mode, recording=self.recording_state, demo=self.demo,
                    rates=rates, ready=ready, error=self.error, info_error=self.info_error,
                    sync=sync,
                    camera_ready=camera_ready, camera_settings=self.camera_settings,
                    camera_requested_settings=dict(exposure_us=self.config.exposure_us, gain_db=self.config.gain_db),
                    camera_update_pending=self.camera_update is not None or self.auto_tune is not None,
                    auto_tune=(dict(iteration=self.auto_tune["iteration"], brightness=self.auto_tune.get("brightness"))
                               if self.auto_tune else None),
                    overlay_enabled=self.config.overlay_enabled, overlay_error=self.overlay_error,
                    bag=str(writer.path) if writer else self.last_bag,
                    elapsed=now - writer.started if writer else 0,
                    bytes=writer.bytes if writer else 0,
                    recorded_messages=dict(writer.counts) if writer else {},
                    log_path=str(self.log_path) if self.log_path else "",
                    summary=self.last_summary, deleting=self.deleting,
                    deletable_bag=self.last_bag_info if not writer else None)

    def _select_output(self, root):
        if self.writer:
            return
        root = str(Path(root).expanduser().resolve())
        if root != self.selected_root:
            self.last_summary = None
        self.selected_root = root
        self.last_bag_info = find_latest_bag(root)
        self.last_bag = self.last_bag_info["path"] if self.last_bag_info else ""
        self.error = ""

    def _delete_bag(self, confirmed):
        if self.writer or self.recording_state != "idle":
            raise RuntimeError("Stop recording and wait for bag finalization before deleting a bag")
        self.deleting = True
        self.emit("snapshot", self._snapshot())
        try:
            delete_confirmed_bag(self.selected_root, confirmed["path"], confirmed["session_id"])
            self.log(f"BAG DELETED: {confirmed['path']}")
            self.last_summary = None
            self._select_output(self.selected_root)
            self.emit("deleted", confirmed["path"])
        finally:
            self.deleting = False

    def _receive(self, topic, payload, received_ns=None):
        if self.state not in ("starting", "running"):
            return
        received_ns = time.time_ns() if received_ns is None else received_ns
        if topic == "/livox/diagnostics":
            from rclpy.serialization import deserialize_message
            from std_msgs.msg import String
            if self._recording_cutoff_ns is None or received_ns <= self._recording_cutoff_ns:
                self.time_lock.observe(json.loads(deserialize_message(payload, String).data))
            self.latest[topic] = payload
            self._write_record(topic, payload, received_ns)
            return
        if topic == "/camera/meta":
            from rclpy.serialization import deserialize_message
            from flir_camera_msgs.msg import ImageMetaData
            message = deserialize_message(payload, ImageMetaData)
            self._camera_settings_readback(message)
        if topic.startswith("/camera/") and self.camera_mapper is not None:
            header_ns = serialized_stamp(payload)
            self.camera_pending.setdefault(header_ns, {})[topic] = (payload, received_ns)
            if topic == "/camera/meta":
                self.camera_mapper.add_metadata(message, received_ns=received_ns)
            self._flush_camera()
            return
        self._accept_sensor(topic, payload, received_ns)

    def _write_record(self, topic, payload, timestamp=None):
        """Record only messages within the receive-time stop boundary."""
        if self.writer is None or self._recording_stop_error:
            return False
        timestamp = time.time_ns() if timestamp is None else timestamp
        if self._recording_cutoff_ns is not None and timestamp > self._recording_cutoff_ns:
            self._recording_excluded[topic] += 1
            return False
        self.writer.write(topic, payload, timestamp)
        return True

    def _flush_camera(self):
        from rclpy.serialization import serialize_message
        from std_msgs.msg import String
        required = ("/camera/image_raw", "/camera/camera_info", "/camera/meta")
        now_ns = time.time_ns()
        for header_ns, group in list(self.camera_pending.items()):
            mapping = self.camera_mapper.lookup(header_ns)
            if mapping is not None and all(topic in group for topic in required):
                # Metadata/info may arrive after Stop Recording. The image's
                # receive time defines one atomic frame boundary for all four
                # records, including the trigger association provenance.
                frame_received_ns = group["/camera/image_raw"][1]
                for topic in required:
                    raw, _ = group[topic]
                    raw = replace_serialized_stamp(raw, mapping["stamp_ns"])
                    self._accept_sensor(topic, raw, frame_received_ns)
                provenance = dict(mapping, image_receive_unix_ns=frame_received_ns)
                payload = serialize_message(String(data=json.dumps(provenance)))
                self.latest["/sync/camera"] = payload
                self._write_record("/sync/camera", payload, frame_received_ns)
                del self.camera_pending[header_ns]
            elif now_ns - min(item[1] for item in group.values()) > 1_000_000_000:
                if "/camera/image_raw" in group:
                    raise RuntimeError("Cannot match camera image/info/metadata to a unique hardware trigger")
                del self.camera_pending[header_ns]
        if len(self.camera_pending) > 32:
            raise RuntimeError("Camera association backlog exceeded 32 frames")

    def _accept_sensor(self, topic, payload, received_ns=None):
        if self.state not in ("starting", "running"):
            return
        if (self.mode == "camera" and not topic.startswith("/camera/")
                and not (self.config.overlay_enabled and topic == "/livox/points")):
            return
        if topic == "/camera/meta":
            self.latest[topic] = payload
            self._write_record(topic, payload, received_ns)
            return
        if (topic == "/livox/imu" and self.imu_monitor is not None and
                (self._recording_cutoff_ns is None or received_ns is None or
                 received_ns <= self._recording_cutoff_ns)):
            # Reconstruct callback arrival intervals rather than the worker's
            # batch-drain timing. This assumes no intervening host clock step.
            arrival = (time.monotonic_ns() + int(received_ns) - time.time_ns()
                       if received_ns is not None else None)
            self.imu_monitor.observe(serialized_stamp(payload), received_ns=arrival)
        if topic == "/camera/camera_info":
            from rclpy.serialization import deserialize_message
            from sensor_msgs.msg import CameraInfo
            message = deserialize_message(payload, CameraInfo)
            expected = self.intrinsic
            valid = (message.width == expected["image_width"] and message.height == expected["image_height"]
                     and message.distortion_model == expected["distortion_model"])
            for actual, wanted in [(message.k, expected["camera_matrix"]["data"]),
                                   (message.d, expected["distortion_coefficients"]["data"])]:
                valid = valid and len(actual) == len(wanted) and all(
                    math.isclose(float(a), float(b), rel_tol=1e-7, abs_tol=1e-8)
                    for a, b in zip(actual, wanted))
            self.info_valid = valid
            self.info_error = "" if valid else "CameraInfo does not match the selected camera intrinsics"
            if not valid:
                return
        now = time.monotonic()
        self.rates.observe(topic, now)
        self.latest[topic] = payload
        if topic == "/livox/points":
            self.cloud_history.append((now, payload))
        if self.writer:
            try:
                self._write_record(topic, payload, received_ns)
            except Exception as error:
                self._stop_recording(f"write_error: {error}", complete=False)
                self.error = str(error)
                self.log(f"Recording error: {error}")

    def _initialize_ros(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, TimeReference
        from std_msgs.msg import String
        from flir_camera_msgs.msg import ImageMetaData
        from rcl_interfaces.srv import SetParametersAtomically
        from ros_ingress import RosIngress
        self.context = Context()
        rclpy.init(args=[], context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("mid360_capture_monitor", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.ingress = RosIngress()
        classes = {"/livox/points": PointCloud2, "/camera/image_raw": Image,
                   "/livox/imu": Imu, "/camera/camera_info": CameraInfo,
                   "/camera/meta": ImageMetaData, "/livox/diagnostics": String}
        camera_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        # 5 sensor-data samples covered only 25 ms of IMU. Keep receive callbacks
        # independent of preview, command handling, association and disk writes.
        imu_qos = QoSProfile(depth=2048, reliability=ReliabilityPolicy.RELIABLE)
        lidar_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.subscriptions = [self.node.create_subscription(
            cls, topic, lambda raw, t=topic: self.ingress.put(t, raw),
            camera_qos if topic.startswith("/camera/") else
            imu_qos if topic == "/livox/imu" else lidar_qos, raw=True)
            for topic, cls in classes.items()]
        self.status_publisher = self.node.create_publisher(String, "/sensor_capture/status", 1)
        self.status_type = String
        self.sync_publishers = {
            topic: self.node.create_publisher(cls, topic, 100)
            for topic, cls in (("/sync/pps", TimeReference), ("/sync/trigger", TimeReference), ("/sync/status", String))}
        self.camera_parameter_client = self.node.create_client(SetParametersAtomically, "/camera/set_parameters_atomically")
        self.ros_stop.clear()
        self.ros_error = None
        def receive_loop():
            try:
                while not self.ros_stop.is_set():
                    self.executor.spin_once(timeout_sec=.02)
            except Exception as error:
                self.ros_error = error
        self.ros_thread = threading.Thread(target=receive_loop, name="ros-sensor-receiver", daemon=False)
        self.ros_thread.start()

    def _drain_ingress(self):
        if self.ros_error:
            raise RuntimeError(f"ROS receive thread failed: {self.ros_error}")
        if self.ingress:
            self.ingress.raise_if_failed()
            deadline = time.monotonic() + .02
            while time.monotonic() < deadline:
                try:
                    item = self.ingress.get_nowait()
                except queue.Empty:
                    break
                self._receive(*item)

    def _camera_settings_readback(self, message):
        self.camera_settings = dict(exposure_us=float(message.exposure_time), gain_db=float(message.gain),
                                    max_exposure_us=float(message.max_exposure_time), received=time.monotonic())

    def _receive_camera_metadata(self, message):
        from rclpy.serialization import serialize_message
        self._camera_settings_readback(message)
        self._receive("/camera/meta", serialize_message(message))

    def _drain_sync(self):
        if not self.sync_clock:
            return
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import TimeReference
        from std_msgs.msg import String
        while True:
            try:
                item = self.sync_clock.messages.get_nowait()
            except queue.Empty:
                break
            if item[0] == "status":
                received = time.time_ns()
                self.sync_status = item[1]
                topic = "/sync/status"
                message = String(data=json.dumps(item[1]))
                self.log(f"ESP32: {item[1]['state']}" + (f" — {item[1]['error']}" if item[1].get('error') else ""))
                if self.writer:
                    self.writer.update_summary(sync=dict(item[1]))
            else:
                _, row, received = item
                kind, session, index, second, esp_us, sensor_ns = row
                topic = "/sync/pps" if kind == "P" else "/sync/trigger"
                message = TimeReference()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(received, 10**9)
                message.time_ref.sec, message.time_ref.nanosec = divmod(sensor_ns, 10**9)
                message.source = json.dumps(dict(device="esp32", kind=kind, session=session,
                                                  index=index, second_index=second, esp_us=esp_us))
                if (kind == "T" and self.camera_mapper is not None and
                        self.state in ("starting", "running")):
                    timing = self.sync_clock.snapshot()
                    uncertainty = round(float(timing.get("best_q_rtt_us", 0)) * 500) + 1_500_000
                    self.camera_mapper.add_trigger(session, index, sensor_ns, received_ns=received,
                                                   uncertainty_ns=uncertainty)
                    self._flush_camera()
            payload = serialize_message(message)
            self.latest[topic] = payload
            if self.node:
                self.sync_publishers[topic].publish(message)
            if self.writer and topic in self.writer.topics:
                self._write_record(topic, payload, received)

    def _emit_preview(self, now):
        if not self.preview_enabled or self.state not in ("starting", "running") or now - self._last_preview < .25:
            return
        count = self.rates.counts["/camera/image_raw"]
        payload = self.latest.get("/camera/image_raw")
        if not payload or count == self._preview_count:
            return
        self._last_preview, self._preview_count = now, count
        try:
            from camera_preview import make_preview
            scale = (self.config.exposure_us / 10000 * 10 ** ((self.config.gain_db - 12) / 20)) if self.demo else 1.0
            overlay = None
            if self.config.overlay_enabled and self.overlay_projector:
                from lidar_overlay import closest_cloud
                image_time = self.rates.samples["/camera/image_raw"][-1]
                selected = closest_cloud(self.cloud_history, image_time, now)
                overlay = dict(projector=self.overlay_projector, cloud=selected[1] if selected else None,
                               near=self.config.overlay_near_m, far=self.config.overlay_far_m,
                               status=self.overlay_error or ("Live" if selected else "Waiting for matching LiDAR points"))
            self.emit("camera_preview", make_preview(payload, scale, overlay=overlay))
        except Exception as error:
            self.emit("camera_preview_error", str(error))

    def _load_overlay_projector(self):
        from lidar_overlay import LidarProjector
        self.overlay_projector = LidarProjector.from_workspace(self.config.workspace, self.intrinsic, self.demo)

    def _start_overlay_lidar(self):
        if self.demo or self.mode != "camera" or self.overlay_lidar or not self.config.overlay_enabled:
            return
        if self.node.count_publishers("/livox/points"):
            self.log("LiDAR overlay uses the existing point-cloud publisher")
            return
        try:
            from lidar_preview import PreviewLidar
            self.overlay_lidar = PreviewLidar(self.config)
            self.log(f"Starting optional LiDAR overlay. Log: {self.overlay_lidar.log_path}")
        except Exception as error:
            self.overlay_error = str(error)
            self.log("LiDAR overlay unavailable: " + self.overlay_error)

    def _stop_overlay_lidar(self):
        lidar, self.overlay_lidar = self.overlay_lidar, None
        if lidar:
            lidar.stop()

    def _poll_overlay_lidar(self, now):
        if not self.overlay_lidar or now - self._last_overlay_poll < .5:
            return
        self._last_overlay_poll = now
        try:
            self.overlay_lidar.poll()
            if now - self.overlay_lidar.started > 35 and not self.rates.snapshot(now)["/livox/points"]["fresh"]:
                raise RuntimeError("No LiDAR points received. Check Ethernet, power and the IP addresses in Settings")
        except Exception as error:
            self.overlay_error = str(error)
            self.log("LiDAR overlay unavailable: " + self.overlay_error)
            self._stop_overlay_lidar()

    def _set_overlay_settings(self, values):
        changes = {name: values[name] for name in ("overlay_enabled", "overlay_near_m", "overlay_far_m")}
        if self.state == "stopped":
            changes["workspace"] = values["workspace"]
        proposed = dataclasses.replace(self.config, **changes).normalized()
        if proposed.overlay_enabled:
            from lidar_overlay import LidarProjector
            intrinsic = self.intrinsic if self.state != "stopped" else load_intrinsics(
                Path(proposed.workspace) / "src/livox_pointcloud_bridge/config/flir_raw_fisheye.yaml")
            self.overlay_projector = LidarProjector.from_workspace(proposed.workspace, intrinsic, self.demo)
        self.config, self.overlay_error = proposed, ""
        self._preview_count = self._last_preview = 0
        if not proposed.overlay_enabled:
            self.cloud_history.clear()
            self._emit_preview(time.monotonic())
            self._stop_overlay_lidar()
        elif self.state == "running":
            self._start_overlay_lidar()
        self.emit("overlay_settings_result", dict(successful=True, enabled=proposed.overlay_enabled,
                  overlay_near_m=proposed.overlay_near_m, overlay_far_m=proposed.overlay_far_m))

    def _finish_camera_update(self, successful, message):
        pending, self.camera_update = self.camera_update, None
        if successful:
            self.config = dataclasses.replace(self.config, exposure_us=pending["exposure_us"], gain_db=pending["gain_db"])
        if pending.get("source") == "auto" and self.auto_tune:
            if not successful:
                self._finish_auto_tune(False, "Auto Tune failed: " + message)
            elif self.auto_tune["phase"] == "finalize":
                limited = self.auto_tune.get("limited", False)
                self._finish_auto_tune(True, "Auto Tune finished. " + message
                                       + (". Brightness target was not fully reached; check the preview" if limited else ""))
            else:
                self.auto_tune.update(phase="settle", wait_until=time.monotonic() + .4,
                                      frames_after=self.rates.counts["/camera/image_raw"] + 3)
            return
        self.emit("camera_update_result", dict(successful=successful, message=message,
                  exposure_us=pending["exposure_us"], gain_db=pending["gain_db"]))
        self.log(message)

    def _apply_camera_settings(self, values, from_auto=False):
        if self.state != "running" or not self._snapshot()["camera_ready"]:
            raise RuntimeError("Start the camera and wait for live images before applying settings")
        if self.writer or self.recording_state != "idle":
            raise RuntimeError("Stop recording before changing exposure or gain")
        if self.camera_update:
            raise RuntimeError("A camera settings update is already in progress")
        if self.auto_tune and not from_auto:
            raise RuntimeError("Wait for Auto Tune to finish before changing camera settings")
        proposed = dataclasses.replace(self.config, exposure_us=float(values["exposure_us"]),
                                       gain_db=float(values["gain_db"])).normalized()
        self.error = ""
        if self.demo:
            self.camera_update = dict(exposure_us=proposed.exposure_us, gain_db=proposed.gain_db,
                                      source="auto" if from_auto else "manual")
            self.camera_settings = dict(exposure_us=proposed.exposure_us, gain_db=proposed.gain_db,
                                        max_exposure_us=90000., received=time.monotonic())
            self._finish_camera_update(True, "Demo camera settings applied")
            return
        if not self.camera_parameter_client.service_is_ready():
            raise RuntimeError("The camera settings service is not available yet")
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter
        request = SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in (
                ("exposure_auto", "Off"), ("gain_auto", "Off"),
                ("exposure_time", proposed.exposure_us), ("gain", proposed.gain_db))])
        self.camera_update = dict(exposure_us=proposed.exposure_us, gain_db=proposed.gain_db,
                                  source="auto" if from_auto else "manual",
                                  future=self.camera_parameter_client.call_async(request),
                                  deadline=time.monotonic() + 5, accepted_at=None)

    def _poll_camera_update(self, now):
        pending = self.camera_update
        if not pending or self.demo:
            return
        try:
            if pending["accepted_at"] is None and pending["future"].done():
                response = pending["future"].result()
                if not response.result.successful:
                    raise RuntimeError(response.result.reason or "The camera rejected these settings")
                pending["accepted_at"] = now
            actual = self.camera_settings
            # This driver reports parameter success even for some hardware errors.
            # Confirm exposure and gain using fresh per-frame chunk metadata.
            if (pending["accepted_at"] is not None and actual
                    and actual["received"] > pending["accepted_at"]):
                if (math.isclose(actual["exposure_us"], pending["exposure_us"], rel_tol=.01, abs_tol=15)
                        and math.isclose(actual["gain_db"], pending["gain_db"], abs_tol=.15)):
                    self._finish_camera_update(True, f"Camera confirmed {actual['exposure_us']:.0f} µs / {actual['gain_db']:.1f} dB")
                    return
            if now > pending["deadline"]:
                detail = f" Camera reports {actual['exposure_us']:.0f} µs / {actual['gain_db']:.1f} dB." if actual else " No camera readback received."
                raise RuntimeError("Camera settings could not be confirmed." + detail)
        except Exception as error:
            self._finish_camera_update(False, str(error))

    def _start_auto_tune(self):
        if self.state != "running" or not self._snapshot()["camera_ready"]:
            raise RuntimeError("Start the camera and wait for live images before Auto Tune")
        if self.writer or self.recording_state != "idle":
            raise RuntimeError("Stop recording before using Auto Tune")
        if self.camera_update or self.auto_tune:
            raise RuntimeError("A camera settings update is already in progress")
        if not self.camera_settings or self.camera_settings["exposure_us"] <= 0:
            raise RuntimeError("Wait for valid camera exposure/gain readback before Auto Tune")
        now = time.monotonic()
        self.error = ""
        self.auto_tune = dict(started=now, deadline=now + 20, phase="settle", iteration=0,
                              wait_until=now + .4, frames_after=self.rates.counts["/camera/image_raw"] + 3,
                              best=None, brightness=None)
        self.log("Auto Tune started; exposure ≤10 ms, gain ≤30 dB, then fixed settings for capture")

    def _finish_auto_tune(self, successful, message):
        tuning, self.auto_tune = self.auto_tune, None
        self.emit("camera_update_result", dict(successful=successful, automatic=True, message=message,
                  exposure_us=self.config.exposure_us, gain_db=self.config.gain_db,
                  brightness=tuning.get("brightness"), limited=tuning.get("limited", False)))
        self.log(message)

    def _poll_auto_tune(self, now):
        tuning = self.auto_tune
        if not tuning or self.camera_update:
            return
        try:
            if now > tuning["deadline"]:
                raise RuntimeError("Auto Tune timed out. Settings were not saved; check the camera preview")
            if (now < tuning["wait_until"] or self.rates.counts["/camera/image_raw"] < tuning["frames_after"]
                    or not self._snapshot()["camera_ready"]):
                return
            actual = self.camera_settings
            if not actual or (not self.demo and now - actual["received"] > 1):
                return
            from camera_preview import make_preview
            from camera_auto_tune import (BRIGHTNESS_TOLERANCE, MAX_EXPOSURE_US, MIN_EXPOSURE_US,
                                           TARGET_BRIGHTNESS, suggest_settings)
            scale = self.config.exposure_us / 10000 * 10 ** ((self.config.gain_db - 12) / 20) if self.demo else 1.
            preview = make_preview(self.latest["/camera/image_raw"], scale)
            brightness = preview["brightness"]
            tuning.update(iteration=tuning["iteration"] + 1, brightness=brightness)
            score = abs(math.log((brightness + 1) / (TARGET_BRIGHTNESS + 1)))
            if (MIN_EXPOSURE_US - 15 <= actual["exposure_us"] <= MAX_EXPOSURE_US + 15
                    and (tuning["best"] is None or score < tuning["best"]["score"])):
                tuning["best"] = dict(exposure_us=float(round(max(MIN_EXPOSURE_US, min(MAX_EXPOSURE_US, actual["exposure_us"])))),
                                      gain_db=round(max(0., min(30., actual["gain_db"])), 1),
                                      brightness=brightness, score=score)
            suggestion = suggest_settings(brightness, actual["exposure_us"], actual["gain_db"])
            if self.preview_enabled and not self.config.overlay_enabled:
                self.emit("camera_preview", preview)
            if suggestion["done"] or tuning["iteration"] >= 10:
                selected = (dict(exposure_us=float(round(max(MIN_EXPOSURE_US, min(MAX_EXPOSURE_US, actual["exposure_us"])))),
                                 gain_db=round(max(0., min(30., actual["gain_db"])), 1), brightness=brightness)
                            if suggestion["done"] else tuning["best"] or suggestion)
                tuning.update(phase="finalize", brightness=selected["brightness"],
                              limited=abs(selected["brightness"] - TARGET_BRIGHTNESS) > BRIGHTNESS_TOLERANCE)
                self._apply_camera_settings(selected, from_auto=True)
            else:
                self._apply_camera_settings(suggestion, from_auto=True)
        except Exception as error:
            self._finish_auto_tune(False, str(error))

    def _start_sensors(self, config, camera_only=False):
        if self.state != "stopped":
            return
        self.state, self.error = "starting", ""
        self.mode = "camera" if camera_only else "sensors"
        self.camera_settings = None
        self.overlay_error = ""
        self.cloud_history.clear()
        self._preview_count = 0
        self.sync_status = dict(state="preview" if camera_only else "connecting", healthy=False,
                                stop_acknowledged=False)
        self.camera_startup_log = self.log_buffer = ""
        self.pending_launch = None
        self.emit("snapshot", self._snapshot())
        self.config = config.normalized()
        self.time_lock.reset()
        self.camera_pending.clear()
        from imu_monitor import ImuMonitor
        self.imu_monitor = ImuMonitor()
        self.camera_mapper = None
        if not camera_only and not self.demo:
            from trigger_timestamp import TriggerTimestampMapper
            self.camera_mapper = TriggerTimestampMapper(timestamp_reference="end", midpoint=True)
        if self.ingress:
            from ros_ingress import RosIngress
            self.ingress = RosIngress()
        self._select_output(self.config.output_root)
        workspace = Path(self.config.workspace)
        self.intrinsic = load_intrinsics(workspace / "src/livox_pointcloud_bridge/config/flir_raw_fisheye.yaml")
        self.rates, self.latest = ReceiveRates(), {}
        self.info_valid, self.info_error = False, ""
        self.last_summary = None
        if self.demo:
            self.sync_status = dict(state="simulated", healthy=False, stop_acknowledged=False)
            self.generator = DemoSource(self.intrinsic)
            self.intrinsic = self.generator.intrinsic
            if self.config.overlay_enabled:
                self._load_overlay_projector()
            self.state = "running"
            self.camera_settings = dict(exposure_us=self.config.exposure_us, gain_db=self.config.gain_db,
                                        max_exposure_us=90000., received=time.monotonic())
            self.log("DEMO: simulated 10 Hz LiDAR, 10 Hz camera and 200 Hz IMU; no hardware or DDS is accessed.")
            return
        if self.config.overlay_enabled:
            try:
                self._load_overlay_projector()
            except Exception as error:
                self.overlay_error = str(error)
                self.overlay_projector = None
        if self.node is None:
            self._initialize_ros()
        discovery_deadline = time.monotonic() + 1.0
        while time.monotonic() < discovery_deadline:
            time.sleep(.02)
        required_topics = ["/camera/image_raw", "/camera/camera_info"] if camera_only else [*TOPICS, "/livox/lidar"]
        active = [t for t in required_topics if self.node.count_publishers(t)]
        if not camera_only and self.node.count_publishers("/sync/trigger") > 1:
            active.append("/sync/trigger")  # Exclude this monitor's idle publisher.
        if active:
            raise RuntimeError(f"Another driver is publishing these topics: {active}. Stop it before starting this session.")
        if not camera_only and self.config.trace_bind and not shutil.which("strace"):
            raise RuntimeError("Install strace or turn off bind tracing in Settings")
        from ament_index_python.packages import get_package_prefix
        packages = ("spinnaker_camera_driver",) if camera_only else ("livox_ros_driver2", "livox_pointcloud_bridge", "spinnaker_camera_driver")
        for package in packages:
            get_package_prefix(package)
        lidar_config = None
        if not camera_only:
            lidar_config = json.loads((workspace / "src/livox_ros_driver2/config/MID360s_config.json").read_text())
            import ipaddress
            lidar_config["lidar_configs"][0]["ip"] = str(ipaddress.IPv4Address(self.config.lidar_ip))
            lidar_config = check_lidar_network(lidar_config, self.config.host_ip or None)
        logs = Path(self.config.output_root).parent / "capture_logs" / datetime.datetime.now().strftime("gui_%Y%m%d_%H%M%S_%f")
        logs.mkdir(parents=True, exist_ok=False)
        runtime = logs / "lidar_runtime.json"
        if lidar_config is not None:
            runtime.write_text(json.dumps(lidar_config, indent=2) + "\n")
        self.log_path, self.log_offset = logs / "drivers.log", 0
        self.log_file = self.log_path.open("wb")
        command = ["ros2", "launch", str(Path(__file__).with_name("static_calib.launch.py")),
                   f"camera_serial:={self.config.camera_serial}",
                   f"camera_info:={workspace / 'src/livox_pointcloud_bridge/config/flir_raw_fisheye.yaml'}",
                   f"camera_only:={str(camera_only).lower()}",
                   f"hardware_trigger:={str(not camera_only).lower()}",
                   f"exposure_us:={self.config.exposure_us}",
                   f"gain_db:={self.config.gain_db}", f"trace_bind:={str(self.config.trace_bind).lower()}"]
        if lidar_config is not None:
            command.append(f"lidar_config:={runtime}")
        env = os.environ.copy()
        env["ROS_LOG_DIR"] = str(logs / "ros")
        self.startup_deadline = time.monotonic() + 45
        if camera_only:
            self.process = subprocess.Popen(command, stdout=self.log_file, stderr=subprocess.STDOUT,
                                            start_new_session=True, env=env)
        else:
            from esp32_sync import ESP32Clock
            self.pending_launch = (command, env)
            self.sync_clock = ESP32Clock(self.config.esp32_port, logs)
            self.sync_clock.start()
            self.log(f"Connecting ESP32 at {self.config.esp32_port}; waiting for X acknowledgement before opening the camera.")
        self.log(f"Starting {'camera preview' if camera_only else 'LiDAR, camera and point-cloud bridge'}. Driver log: {self.log_path}")

    def _start_recording(self, root):
        if self.writer is not None:
            return
        snapshot = self._snapshot()
        if self.state != "running" or not snapshot["ready"]:
            raise RuntimeError("Wait for live LiDAR, camera, IMU and matching CameraInfo before recording")
        if self.camera_update or self.auto_tune:
            raise RuntimeError("Wait for the exposure/gain update to finish before recording")
        self.recording_state = "starting"
        self._recording_cutoff_ns = None
        self._recording_stop_error = ""
        self._recording_excluded.clear()
        self.error = ""
        self.emit("snapshot", self._snapshot())
        settings = dataclasses.asdict(self.config)
        settings["output_root"] = str(Path(root or self.config.output_root).expanduser().resolve())
        sync_info = self.sync_clock.snapshot() if self.sync_clock else None
        from async_bag_writer import AsyncBagWriter
        self.writer = AsyncBagWriter(lambda: BagSession(settings["output_root"], self.demo, settings, sync_info=sync_info))
        if sync_info:
            lock = self.time_lock.snapshot()
            self.writer.update_summary(hardware_synchronized=True, camera_timestamp_remapped=True,
                                       time_lock_verified=lock["time_lock_verified"],
                                       gps_lock_verified=lock["gps_lock_verified"], ptp_lock_verified=lock["ptp_lock_verified"],
                                       time_lock=lock, camera_mapping=self.camera_mapper.snapshot(),
                                       timestamp_definition="ESP32 trigger + TriggerDelay + half exposure (Blackfly S chunk=end)",
                                       absolute_host_epoch_uncertainty_us=float(sync_info.get("best_q_rtt_us", 0)) / 2 + 1500)
        if self.imu_monitor:
            from imu_monitor import ImuMonitor
            self.imu_monitor = ImuMonitor()
        self.selected_root = settings["output_root"]
        self._write_record("/camera/camera_info", self.latest["/camera/camera_info"])
        if sync_info:
            for topic in SYNC_TOPICS:
                self._write_record(topic, self.latest[topic])
        self.recording_state = "recording"
        self.last_summary = None
        self.log(f"Recording {self.writer.storage.upper()} bag: {self.writer.path}")

    def _check_recording_health(self):
        if not self.writer:
            return
        self.writer.raise_if_failed()
        if self.sync_clock and not self.time_lock.snapshot()["time_lock_verified"]:
            self.writer.update_summary(hardware_synchronized=False, time_lock_verified=False,
                                       gps_lock_verified=False, ptp_lock_verified=False,
                                       time_lock=self.time_lock.snapshot())
            self._stop_recording("time_lock_lost", complete=False)
        elif self.camera_mapper and not self.camera_mapper.snapshot()["ready"]:
            self.writer.update_summary(hardware_synchronized=False, camera_timestamp_remapped=False)
            self._stop_recording("camera_trigger_mapping_lost", complete=False)

    def _pending_camera_before(self, cutoff_ns):
        return [dict(original_header_ns=header_ns,
                     missing_topics=[topic for topic in ("/camera/image_raw", "/camera/camera_info", "/camera/meta")
                                     if topic not in group])
                for header_ns, group in self.camera_pending.items()
                if "/camera/image_raw" in group and group["/camera/image_raw"][1] <= cutoff_ns]

    def _drain_recording_boundary(self, cutoff_ns, timeout_seconds=1.0):
        deadline = time.monotonic() + timeout_seconds
        # Allow one receive-loop turn to settle. Receipt timestamps and queue
        # insertion are atomic in RosIngress; pending_before cannot miss an
        # already accepted pre-cutoff callback.
        settle_until = time.monotonic() + .02
        while time.monotonic() < deadline:
            self._drain_sync()
            self._drain_ingress()
            if self.camera_mapper:
                self._flush_camera()
            if self._recording_stop_error:
                raise RuntimeError(self._recording_stop_error)
            self.writer.raise_if_failed()
            pending = self.ingress.pending_before(cutoff_ns) if self.ingress else 0
            if not pending and not self._pending_camera_before(cutoff_ns) and time.monotonic() >= settle_until:
                return
            time.sleep(.002)

    def _stop_recording(self, reason="user_stop", complete=True):
        if self._recording_finalizing:
            # A write failure while draining may recurse through _accept_sensor.
            # The outer finalizer still owns and must close this writer exactly once.
            self._recording_stop_error = reason
            return
        if self.writer is None:
            self.recording_state = "idle"
            return
        normal_stop = (reason in ("user_stop", "sensors_stopped", "application_closed") and
                       complete and self.state == "running")
        self._recording_finalizing = True
        self._recording_stop_error = ""
        self._recording_cutoff_ns = time.time_ns() if normal_stop else None
        self.recording_state = "finalizing"
        writer = self.writer
        try:
            self.emit("snapshot", self._snapshot())
            if normal_stop:
                try:
                    self._drain_recording_boundary(self._recording_cutoff_ns)
                except Exception as error:
                    complete = False
                    reason = f"{reason}; stop_drain_failed: {error}"
            pending_ingress = (self.ingress.pending_before(self._recording_cutoff_ns)
                               if normal_stop and self.ingress else 0)
            pending_camera = self._pending_camera_before(self._recording_cutoff_ns) if normal_stop else []
            if pending_ingress or pending_camera or self._recording_stop_error:
                complete = False
                reason = f"{reason}; incomplete_stop_boundary"
            self.writer = None
            try:
                if hasattr(writer, "update_summary"):
                    writer.update_summary(imu_integrity=self.imu_monitor.snapshot() if self.imu_monitor else {},
                                          ingress=self.ingress.snapshot() if self.ingress else {},
                                          stop_boundary=dict(
                                              receive_cutoff_unix_ns=self._recording_cutoff_ns,
                                              drain_timeout_seconds=1.0 if normal_stop else 0.0,
                                              pending_precutoff_messages=pending_ingress,
                                              pending_precutoff_camera_frames=pending_camera,
                                              excluded_after_cutoff=dict(self._recording_excluded),
                                              error=self._recording_stop_error))
                    if self.camera_mapper:
                        mapping = self.camera_mapper.snapshot()
                        writer.update_summary(camera_mapping=mapping)
                        if mapping.get("error") or not mapping.get("ready"):
                            writer.update_summary(hardware_synchronized=False, camera_timestamp_remapped=False)
                            complete = False
                            reason = f"{reason}; camera_mapping_invalid_at_stop"
                    if normal_stop and self.sync_clock and not self.demo:
                        esp = self.sync_clock.snapshot()
                        if not esp.get("healthy") or esp.get("error") or self.sync_status.get("error"):
                            writer.update_summary(hardware_synchronized=False, sync=dict(esp),
                                                  esp32_event_health_verified=False)
                            complete = False
                            reason = f"{reason}; esp32_health_lost_at_stop"
                        lock = self.time_lock.snapshot()
                        writer.update_summary(time_lock=lock)
                        if not lock.get("time_lock_verified"):
                            writer.update_summary(hardware_synchronized=False, time_lock_verified=False,
                                                  gps_lock_verified=False, ptp_lock_verified=False)
                            complete = False
                            reason = f"{reason}; time_lock_lost_at_stop"
            except Exception as error:
                complete = False
                reason = f"{reason}; summary_update_failed: {error}"
        except Exception as error:
            complete = False
            reason = f"{reason}; finalization_preparation_failed: {error}"
        # Preparation, summary updates and drain failures must never bypass close.
        self.writer = None
        try:
            self.last_summary = writer.close(reason, complete)
            label = "BAG SAVED" if self.last_summary["complete"] else "PARTIAL BAG SAVED"
            self.log(f"{label}: {writer.path}; messages: {self.last_summary['messages']}")
            self.emit("saved", self.last_summary)
        except Exception as error:
            self.error = f"Bag finalization failed: {error}"
            self.log(self.error)
        finally:
            self.writer = None
            self._recording_cutoff_ns = None
            self._recording_finalizing = False
            self._recording_stop_error = ""
            self.last_bag = str(writer.path)
            self.last_bag_info = find_latest_bag(self.selected_root) if self.selected_root else None
            self.recording_state = "idle"

    def _stop_sensors(self, reason="sensors_stopped"):
        if self.writer:
            # Keep pulses and acquisition alive while completing the receive-time
            # recording boundary. A subsequent X-ack failure is a sensor-stop
            # error; it does not retroactively corrupt an already finalized bag.
            healthy_stop = reason in ("sensors_stopped", "application_closed") and self.state == "running"
            self._stop_recording(reason, complete=healthy_stop)
        self.state = "stopping"
        self.emit("snapshot", self._snapshot())
        clock, sync_stopped = self.sync_clock, True
        if clock:
            self.log("Stopping ESP32 pulses; waiting for X acknowledgement…")
            try:
                sync_stopped = clock.stop()
                self.sync_status = clock.snapshot()
                self._drain_sync()
            except Exception as error:
                sync_stopped = False
                self.sync_status = dict(state="error", healthy=False, stop_acknowledged=False,
                                        error=f"ESP32 stop/metadata error: {error}")
                self.log(self.sync_status["error"])
            finally:
                self.sync_clock = None
            if not sync_stopped:
                self.error = self.sync_status.get("error") or "ESP32 stop was not acknowledged; heartbeat watchdog stops pulses within 3 seconds."
                self.log(self.error)
            else:
                self.log("ESP32 X acknowledged. Pulse outputs are off.")
        self.pending_launch = None
        self._stop_recording(reason, complete=sync_stopped)
        self._stop_overlay_lidar()
        if self.camera_update:
            self._finish_camera_update(False, "Camera settings update cancelled because sensors stopped")
        elif self.auto_tune:
            self._finish_auto_tune(False, "Auto Tune cancelled because sensors stopped; settings were not saved")
        self.generator = None
        process, self.process = self.process, None
        if process:
            self.log("Stopping this session's sensor processes; waiting for driver shutdown…")
            try:
                stop_process(process)
            finally:
                # If the launch parent crashed, remove only its orphaned process group.
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        if self.log_file:
            self.log_file.close()
            self.log_file = None
        self.state = "stopped"
        self.info_valid = False
        self.rates = ReceiveRates()
        self.latest.clear()
        self.cloud_history.clear()
        self.camera_settings = None
        self.emit("camera_preview_stopped", None)
        self.log("Sensors stopped. Recorded bags have been finalized.")

    def _poll_process(self):
        if self.sync_clock:
            self._drain_sync()
            sync = self.sync_clock.snapshot()
            if sync.get("error"):
                raise RuntimeError(f"ESP32 sync failed: {sync['error']}")
            if sync["state"] == "stopped":
                raise RuntimeError("ESP32 clock stopped unexpectedly")
            if self.pending_launch and sync["state"] == "waiting_for_camera":
                command, env = self.pending_launch
                self.process = subprocess.Popen(command, stdout=self.log_file, stderr=subprocess.STDOUT,
                                                start_new_session=True, env=env)
                self.pending_launch = None
                self.log("ESP32 outputs are off. Opening the camera in Line3 trigger mode…")
            if time.monotonic() > self.startup_deadline and self.state == "starting":
                raise RuntimeError("Hardware sync startup timed out; camera/ESP32 did not become ready")
        if self.process is None:
            return
        now = time.monotonic()
        if self.log_path and now - self._last_log_check > .5:
            self._last_log_check = now
            with self.log_path.open("rb") as stream:
                stream.seek(self.log_offset)
                chunk = stream.read(24000)
                self.log_offset = stream.tell()
            self.log_buffer += chunk.decode(errors="replace")
            text, _, self.log_buffer = self.log_buffer.rpartition("\n")
            for line in text.splitlines()[-25:]:
                self.log(line)
            failure = sdk_startup_error(text)
            if failure:
                raise RuntimeError(f"{failure}. See {self.log_path}")
            if self.sync_clock and not self.sync_clock.camera_ready.is_set():
                from esp32_sync import camera_trigger_ready
                self.camera_startup_log = (self.camera_startup_log + text + "\n")[-48000:]
                if camera_trigger_ready(self.camera_startup_log):
                    self.sync_clock.camera_ready.set()
                    self.log("Camera is waiting for Line3 rising edges. Sending ARM and starting heartbeats…")
        if self.process.poll() is not None:
            raise RuntimeError(f"A sensor driver exited (code {self.process.returncode}). See {self.log_path}")
        if self.state == "starting":
            snapshot = self._snapshot()
            ready = snapshot["camera_ready"] if self.mode == "camera" else snapshot["ready"]
            if ready:
                self.state = "running"
                self.log("Camera preview is live." if self.mode == "camera" else "All sensor streams are live. Recording is ready.")
                if self.config.overlay_enabled and self.overlay_projector:
                    self._start_overlay_lidar()
            elif now > self.startup_deadline:
                topics = ("/camera/image_raw", "/camera/camera_info") if self.mode == "camera" else TOPICS
                missing = [topic for topic in topics if not self.rates.snapshot(now)[topic]["fresh"]]
                raise RuntimeError(f"Sensor startup timed out. Missing streams: {missing}. {self.info_error}")

    def run(self):
        try:
            while not self.exit_requested:
                try:
                    while True:
                        command, value = self.commands.get_nowait()
                        try:
                            if command == "start":
                                self._start_sensors(value)
                            elif command == "start_preview":
                                self._start_sensors(value, camera_only=True)
                            elif command == "preview_enabled":
                                self.preview_enabled = bool(value)
                            elif command == "camera_settings":
                                self._apply_camera_settings(value)
                            elif command == "auto_camera":
                                self._start_auto_tune()
                            elif command == "overlay_settings":
                                self._set_overlay_settings(value)
                            elif command == "record":
                                self._start_recording(value)
                            elif command == "stop_record":
                                self._stop_recording()
                            elif command == "select_output":
                                self._select_output(value)
                            elif command == "delete":
                                self._delete_bag(value)
                            elif command == "stop":
                                self._stop_sensors()
                            elif command == "shutdown":
                                self._stop_sensors("application_closed")
                                self.exit_requested = True
                        except Exception as error:
                            self.error = str(error)
                            self.log(f"ERROR: {error}")
                            if command in ("start", "start_preview"):
                                self._stop_sensors("startup_error")
                            if command in ("camera_settings", "auto_camera"):
                                self.emit("camera_update_result", dict(successful=False, message=str(error)))
                            if command == "overlay_settings":
                                self.emit("overlay_settings_result", dict(successful=False, message=str(error), enabled=self.config.overlay_enabled))
                            if command == "record":
                                self.recording_state = "idle"
                except queue.Empty:
                    pass
                if self.exit_requested:
                    break
                try:
                    if self.generator:
                        self.generator.tick(self._receive)
                    self._drain_ingress()
                    time.sleep(.001)
                    self._poll_process()
                    now = time.monotonic()
                    self._poll_camera_update(now)
                    self._poll_auto_tune(now)
                    self._poll_overlay_lidar(now)
                    self._emit_preview(now)
                    self._check_recording_health()
                    if self.writer:
                        rates = self.rates.snapshot(now)
                        missing = [topic for topic in TOPICS if not rates[topic]["fresh"]]
                        if missing or not self.info_valid:
                            self._stop_recording(f"stream_interrupted: {missing or self.info_error}", complete=False)
                        elif now - self._last_disk_check > 1:
                            self._last_disk_check = now
                            if shutil.disk_usage(self.writer.path).free < 256 * 1024**2:
                                self._stop_recording("low_disk_space", complete=False)
                    if now - self._last_snapshot > .25:
                        self._last_snapshot = now
                        snapshot = self._snapshot()
                        self.emit("snapshot", snapshot)
                        if self.node:
                            public = {k: snapshot[k] for k in ("state", "recording", "rates", "ready", "bag")}
                            self.status_publisher.publish(self.status_type(data=json.dumps(public)))
                except Exception as error:
                    self.error = str(error)
                    self.log(f"ERROR: {error}")
                    self._stop_recording("sensor_error", complete=False)
                    self._stop_sensors("sensor_error")
        finally:
            try:
                if self.writer or self.process or self.generator or self.overlay_lidar or self.sync_clock:
                    self._stop_sensors("application_closed")
            except Exception as error:
                self.log(f"Shutdown error: {error}")
            self.ros_stop.set()
            if self.ros_thread:
                self.ros_thread.join(timeout=2)
            for cleanup in [lambda: self.executor and self.executor.shutdown(timeout_sec=1),
                            lambda: self.node and self.node.destroy_node(),
                            lambda: self.context and self.context.try_shutdown()]:
                try:
                    cleanup()
                except Exception as error:
                    self.log(f"ROS cleanup error: {error}")
            self.emit("finished", None)
