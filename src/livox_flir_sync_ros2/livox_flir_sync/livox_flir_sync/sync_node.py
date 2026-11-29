"""ROS 2 bridge for the ESP32 PPS/GPRMC/FLIR controller."""
from datetime import datetime, timezone
import json
from pathlib import Path
import queue
import signal
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import TimeReference
from std_msgs.msg import String
from std_srvs.srv import Trigger
import serial

from .protocol import Link, SyncError, run, stop_clock


class SyncNode(Node):
    def __init__(self, stop_event=None):
        super().__init__('livox_flir_sync')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('log_directory', '~/.ros/livox_flir_sync')
        if self.get_parameter('use_sim_time').value:
            raise RuntimeError('Hardware sync requires use_sim_time=false')
        self.add_on_set_parameters_callback(self._validate_parameters)
        self._stop = stop_event if stop_event is not None else threading.Event()
        self.camera = None
        if self.declare_parameter('camera_enabled', False).value:
            from .acquisition import Acquisition
            self.camera = Acquisition(self, self._stop)
        self._messages = queue.Queue(maxsize=512)
        self._failure = None
        self._failure_reported = False
        self.pps_pub = self.create_publisher(TimeReference, 'sync/pps', 100)
        self.trigger_pub = self.create_publisher(TimeReference, 'sync/trigger', 100)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, 'sync/status', status_qos)
        self.stop_service = self.create_service(Trigger, 'sync/stop', self._request_stop)
        self.timer = self.create_timer(0.01, self._drain)
        self._port = str(self.get_parameter('port').value)
        self._log_dir = Path(str(self.get_parameter('log_directory').value)).expanduser()
        self._status({'state': 'connecting', 'port': self._port})
        self._worker = threading.Thread(target=self._serial_worker, name='esp32-sync')
        self._worker.start()

    def _validate_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'use_sim_time' and parameter.value:
                return SetParametersResult(successful=False, reason='Hardware clock cannot use /clock')
            if parameter.name in ('port', 'log_directory'):
                return SetParametersResult(successful=False, reason='Restart node to change serial/log configuration')
        return SetParametersResult(successful=True)

    def _event(self, row, received):
        if self.camera:
            self.camera.event(row)
        self._enqueue(('event', row, received))

    def _enqueue(self, item):
        try:
            self._messages.put_nowait(item)
        except queue.Full:
            raise SyncError('ROS publishing queue overflow; stopping clock to avoid silent event loss')

    def _request_stop(self, request, response):
        self._stop.set()
        response.success = True
        response.message = 'Stop requested; wait for stopped status. Relaunch node to start a new session.'
        return response

    def _status(self, data):
        message = String()
        message.data = json.dumps(data, separators=(',', ':'))
        self.status_pub.publish(message)
        if data['state'] in ('error', 'stop_unconfirmed'):
            self.get_logger().error(message.data)
        else:
            self.get_logger().info(message.data)

    def _serial_worker(self):
        try:
            self._log_dir.mkdir(parents=True, exist_ok=True)
            name = datetime.now(timezone.utc).strftime('sync_%Y%m%dT%H%M%S_%fZ.csv')
            path = self._log_dir / name
            with path.open('x', newline='') as output:
                with serial.Serial(self._port, 115200, timeout=0.05,
                                   write_timeout=0.5, exclusive=True) as port:
                    link = Link(port)
                    try:
                        self._enqueue(('status', {'state': 'initializing', 'csv': str(path)}))
                        run(link, output,
                            on_event=self._event,
                            on_status=lambda value: self._enqueue(('status', value)),
                            should_stop=self._stop.is_set,
                            before_arm=self.camera.prepare if self.camera else None)
                    finally:
                        try:
                            stop_clock(link)
                            self._enqueue(('status', {'state': 'stopped', 'stop_acknowledged': True}))
                        except Exception as exc:
                            self._enqueue(('status', {
                                'state': 'stop_unconfirmed', 'detail': str(exc),
                                'note': 'Firmware watchdog should stop pulses within 3 seconds of last K'}))
        except Exception as exc:
            # Separate slot remains available even if the event queue is full.
            self._failure = str(exc)
            self._stop.set()

    def _drain(self):
        for _ in range(100):
            try:
                item = self._messages.get_nowait()
            except queue.Empty:
                break
            if item[0] == 'status':
                self._status(item[1])
            else:
                _, row, received = item
                kind, session, index, second, esp_us, sensor_ns = row
                message = TimeReference()
                # Receipt time is for latency diagnostics, NOT exposure time.
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(received, 10**9)
                message.time_ref.sec, message.time_ref.nanosec = divmod(sensor_ns, 10**9)
                message.source = json.dumps({
                    'device': 'esp32', 'kind': kind, 'session': session,
                    'index': index, 'second_index': second, 'esp_us': esp_us}, separators=(',', ':'))
                (self.pps_pub if kind == 'P' else self.trigger_pub).publish(message)
        if self._failure is not None and not self._failure_reported:
            self._failure_reported = True
            self._status({'state': 'error', 'detail': self._failure})

    def close(self):
        self._stop.set()
        # Serial cleanup works even after the ROS context stops.
        # Publish final queued status only while the context remains valid.
        self._worker.join()
        if self.camera:
            self.camera.close()
            if self.camera.failure:
                self._failure = self.camera.failure
        if rclpy.ok():
            while not self._messages.empty():
                self._drain()
            self._drain()


def main(args=None):
    # A terminal SIGINT and launch's forwarded SIGINT can arrive consecutively.
    # Keep the ROS context alive until the worker has sent X and received its ACK.
    stop_event = threading.Event()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous_handlers = {}
    for signum in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[signum] = signal.signal(signum, lambda *_: stop_event.set())
    node = None
    try:
        node = SyncNode(stop_event=stop_event)
        while rclpy.ok() and not node._stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.close()
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        finally:
            for signum, handler in previous_handlers.items():
                signal.signal(signum, handler)

    if node is not None and node._failure:
        raise SystemExit(1)
