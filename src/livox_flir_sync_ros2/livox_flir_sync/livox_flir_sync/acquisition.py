"""FLIR capture sharing the MID360 ESP32 session and its PPS timestamp domain."""
from collections import deque
import copy
import json
from pathlib import Path
import threading
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from livox_ros_driver2.msg import CustomMsg

from .camera import Camera
from .matching import CameraMatcher, Trigger
from .protocol import SyncError

NS = 1_000_000_000


class Acquisition:
    def __init__(self, node, stop):
        self.node, self.stop = node, stop
        defaults = dict(camera_serial='', exposure_us=10000.0, gain_db=12.0,
                        camera_info_file='', camera_frame='camera_optical_frame',
                        camera_timestamp_reference='end', timestamp_midpoint=False,
                        exposure_start_offset_us=0.0, max_clock_rtt_ms=10.0,
                        lidar_topic='/livox/lidar', lidar_wait_seconds=30.0)
        self.cfg = {k: node.declare_parameter(k, v).value for k, v in defaults.items()}
        if not self.cfg['camera_serial']:
            raise ValueError('camera_serial is required when camera_enabled=true')
        if not 10 <= self.cfg['exposure_us'] <= 40000:
            raise ValueError('exposure_us must be 10..40000 for the 10 Hz profile')
        if self.cfg['camera_timestamp_reference'] not in ('start', 'end'):
            raise ValueError('camera_timestamp_reference must be start or end')
        if self.cfg['lidar_wait_seconds'] <= 0 or self.cfg['max_clock_rtt_ms'] <= 0:
            raise ValueError('Clock RTT and LiDAR wait limits must be positive')
        self.camera = self.thread = None
        self.failure = None
        self.lock = threading.Lock()
        self.triggers = deque(maxlen=200)
        self.lidar_ns = self.lidar_received = 0
        self.info = CameraInfo()
        if self.cfg['camera_info_file']:
            import yaml
            data = yaml.safe_load(Path(self.cfg['camera_info_file']).expanduser().read_text())
            self.info.width, self.info.height = int(data['image_width']), int(data['image_height'])
            self.info.distortion_model = data['distortion_model']
            self.info.d = data['distortion_coefficients']['data']
            self.info.k = data['camera_matrix']['data']
            self.info.r = data['rectification_matrix']['data']
            self.info.p = data['projection_matrix']['data']
        self.image_pub = node.create_publisher(Image, 'camera/image_raw', 10)
        self.info_pub = node.create_publisher(CameraInfo, 'camera/camera_info', 10)
        self.meta_pub = node.create_publisher(String, 'sync/frame_metadata', 100)
        self.status_pub = node.create_publisher(String, 'sync/camera_status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.lidar_sub = node.create_subscription(CustomMsg, self.cfg['lidar_topic'], self.on_lidar, 10)
        self.state = None
        self.status('waiting')

    def status(self, state, **fields):
        if state != self.state and rclpy.ok():
            self.state = state
            self.status_pub.publish(String(data=json.dumps(dict(state=state, **fields))))
            self.node.get_logger().info(f'FLIR: {state} {fields}')

    def on_lidar(self, message):
        with self.lock:
            self.lidar_ns = message.header.stamp.sec * NS + message.header.stamp.nanosec
            self.lidar_received = time.monotonic_ns()

    def prepare(self, esp_minus_host_us, rtt_us):
        if rtt_us > self.cfg['max_clock_rtt_ms'] * 1000:
            raise SyncError('ESP32 clock RTT too large for unambiguous camera matching')
        self.camera = Camera(str(self.cfg['camera_serial']), self.cfg['exposure_us'], self.cfg['gain_db'])
        latch_rtt, host_ns, camera_ns = self.camera.latch()
        if latch_rtt + rtt_us * 1000 > 16_000_000:
            raise SyncError('Camera/ESP clock uncertainty too large to identify first trigger')
        matcher = CameraMatcher(round(camera_ns - host_ns - esp_minus_host_us * 1000))
        self.camera.begin()  # Camera must accept external triggers before ARM.
        self.thread = threading.Thread(target=self.capture, args=(matcher,), name='flir-capture')
        self.thread.start()

    def event(self, row):
        kind, session, index, second, esp_us, stamp_ns = row
        if kind == 'T':
            with self.lock:
                self.triggers.append((session, Trigger(index, second, esp_us, stamp_ns)))

    def capture(self, matcher):
        last_frame = None
        misses = 0
        started = time.monotonic()
        had_lidar = False
        try:
            while not self.stop.is_set():
                try:
                    image = self.camera.cam.GetNextImage(500)
                except self.camera.p.SpinnakerException as exc:
                    if exc.errorcode != self.camera.p.SPINNAKER_ERR_TIMEOUT:
                        raise
                    if time.monotonic() - started > 8:
                        raise SyncError('No FLIR image for 500 ms after startup; inspect trigger wiring') from exc
                    continue
                try:
                    if image.IsIncomplete():
                        misses += 1
                        if misses >= 3:
                            raise SyncError('Three incomplete/unmatched FLIR frames in sequence')
                        self.node.get_logger().warning('Dropping incomplete FLIR frame')
                        continue
                    camera_ns = int(image.GetTimeStamp())
                    frame_id = int(image.GetFrameID())
                    exposure = float(image.GetChunkData().GetExposureTime())
                    camera_start = camera_ns - round(self.camera.trigger_delay_us * 1000)
                    if self.cfg['camera_timestamp_reference'] == 'end':
                        camera_start -= round(exposure * 1000)
                    event = None
                    deadline = time.monotonic() + 0.3
                    while not self.stop.is_set() and time.monotonic() < deadline:
                        with self.lock:
                            events = list(self.triggers)
                            event = matcher.match(camera_start, [t for _, t in events])
                        if event:
                            session = next(s for s, t in events if t.index == event.index)
                            break
                        self.stop.wait(0.002)
                    if self.stop.is_set():
                        break
                    if event is None:
                        misses += 1
                        if misses >= 3:
                            raise SyncError('Cannot uniquely match camera hardware timestamps to ESP32 triggers')
                        self.node.get_logger().warning('Dropping unmatched FLIR frame')
                        continue
                    misses = 0
                    if last_frame is not None:
                        if frame_id <= last_frame:
                            raise SyncError('FLIR frame counter reset')
                        if frame_id != last_frame + 1:
                            self.node.get_logger().warning(f'FLIR frame gap: {last_frame} -> {frame_id}')
                    last_frame = frame_id
                    with self.lock:
                        lidar_ns, lidar_received = self.lidar_ns, self.lidar_received
                    # This proves a live, common epoch, not the raw packet GPS sync mode.
                    aligned = (time.monotonic_ns() - lidar_received < 2 * NS
                               and abs(lidar_ns - event.stamp_ns) < 2 * NS)
                    if not aligned:
                        if had_lidar or time.monotonic() - started > self.cfg['lidar_wait_seconds']:
                            raise SyncError('MID360 LiDAR missing or timestamps differ from PPS epoch; check IP/GPS/PTP')
                        self.status('waiting_for_lidar_epoch')
                        continue
                    had_lidar = True
                    if event.second < 2:
                        continue
                    offset = round((self.cfg['exposure_start_offset_us'] + self.camera.trigger_delay_us) * 1000)
                    if self.cfg['timestamp_midpoint']:
                        offset += round(exposure * 500)
                    stamp_ns = event.stamp_ns + offset
                    msg = Image()
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, NS)
                    msg.header.frame_id = self.cfg['camera_frame']
                    msg.height, msg.width = image.GetHeight(), image.GetWidth()
                    msg.encoding, msg.is_bigendian, msg.step = 'bayer_rggb8', False, msg.width
                    msg.data = image.GetNDArray().tobytes(order='C')
                    if len(msg.data) != msg.width * msg.height:
                        raise SyncError('Unexpected BayerRG8 image layout')
                    info = copy.deepcopy(self.info)
                    if info.width and (info.width != msg.width or info.height != msg.height):
                        raise SyncError('Calibration resolution differs from camera capture')
                    info.width, info.height, info.header = msg.width, msg.height, msg.header
                    self.image_pub.publish(msg)
                    self.info_pub.publish(info)
                    self.meta_pub.publish(String(data=json.dumps(dict(
                        session=session, frame_id=frame_id, trigger_index=event.index,
                        pps_index=event.second, camera_timestamp_ns=camera_ns,
                        esp_us=event.device_us, stamp_ns=stamp_ns, exposure_us=exposure,
                        trigger_delay_us=self.camera.trigger_delay_us))))
                    self.status('streaming', lidar_epoch_consistent=True, gps_lock_verified=False)
                finally:
                    image.Release()
        except Exception as exc:
            self.failure = str(exc)
            self.node.get_logger().error(self.failure)
            self.status('error', detail=self.failure)
            self.stop.set()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join()  # GetNextImage has a bounded timeout.
        if self.camera:
            self.camera.close()
            self.camera = None
        if self.failure is None:
            self.status('stopped')
