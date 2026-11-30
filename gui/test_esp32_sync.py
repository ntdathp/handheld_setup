"""Clock ownership, trigger readiness and recording tests without sensor hardware."""
from pathlib import Path
import queue
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from esp32_sync import ESP32Clock, camera_trigger_ready, load_protocol
from sensor_capture_core import BagSession, CaptureConfig, CaptureEngine, DemoSource, SYNC_TOPICS, TOPICS
from test_capture_gui import make_workspace

protocol = load_protocol()


class SerialESP:
    def __init__(self):
        self.origin = time.monotonic_ns()
        self.buffer = bytearray()
        self.commands = []
        self.active = self.closed = self.fail = False
        self.frame = 0
        self.lock = threading.Lock()

    def us(self):
        return (time.monotonic_ns() - self.origin) // 1000

    def add(self, value):
        self.buffer.extend(protocol.encode(value))

    def pump(self):
        if self.fail:
            raise OSError('USB disconnected')
        if self.active:
            if self.us() - self.heartbeat > 3000000:
                self.active = False
                self.add('F,2')
                return
            while self.target + self.frame * 100000 <= self.us():
                edge = self.target + self.frame * 100000
                second = self.frame // 10
                if self.frame % 10 == 0:
                    self.add(f'P,{self.session},{second},{second},{edge}')
                self.add(f'T,{self.session},{self.frame},{second},{edge}')
                self.frame += 1

    @property
    def in_waiting(self):
        with self.lock:
            self.pump()
            return min(len(self.buffer), 17)

    def read(self, size):
        time.sleep(.001)
        with self.lock:
            self.pump()
            data = bytes(self.buffer[:size])
            del self.buffer[:size]
            return data

    def write(self, packet):
        with self.lock:
            if self.fail:
                raise OSError('USB disconnected')
            fields = protocol.decode(packet)
            self.commands.append(fields)
            if fields[0] == 'X':
                self.active = False
                self.add('X')
            elif fields[0] == 'Q':
                self.add(f'R,{fields[1]},{self.us()},{self.us()}')
            elif fields[0] == 'A':
                self.session, self.target = map(int, fields[1:3])
                self.heartbeat = self.us()
                self.frame = 0
                self.active = True
                self.add(','.join(fields[:3]))
            elif fields[0] == 'K':
                self.heartbeat = self.us()
        return len(packet)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.closed = True


def wait_for(predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.01)
    raise AssertionError('Timed out waiting for clock state')


class ClockTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.fake = SerialESP()
        self.clock = ESP32Clock('/dev/fake', self.temp.name, serial_factory=lambda *a, **kw: self.fake)

    def tearDown(self):
        if self.clock.ident is not None:
            self.clock.stop()
        self.temp.cleanup()

    def test_camera_must_be_ready_before_arm_and_heartbeats_continue_without_ui_polling(self):
        self.clock.start()
        wait_for(lambda: self.clock.snapshot()['state'] == 'waiting_for_camera')
        self.assertFalse(any(c[0] == 'A' for c in self.fake.commands))
        self.clock.camera_ready.set()
        wait_for(lambda: self.clock.snapshot()['healthy'])
        time.sleep(1.1)  # No GUI, ROS or queue draining during this interval.
        snapshot = self.clock.snapshot()
        self.assertGreaterEqual(snapshot['heartbeat_count'], 3)
        self.assertAlmostEqual(snapshot['trigger_hz'], 10)
        self.assertTrue(self.clock.stop())
        self.assertFalse(self.fake.active)
        self.assertTrue(self.fake.closed)
        self.assertEqual(self.clock.snapshot()['state'], 'stopped')
        self.assertTrue(Path(self.clock.csv_path).read_text().startswith('kind,session'))

    def test_cancel_while_waiting_for_camera_never_arms(self):
        self.clock.start()
        wait_for(lambda: self.clock.snapshot()['state'] == 'waiting_for_camera')
        self.assertTrue(self.clock.stop())
        self.assertFalse(any(c[0] == 'A' for c in self.fake.commands))

    def test_uart_disconnect_does_not_claim_acknowledged_stop(self):
        self.clock.camera_ready.set()
        self.clock.start()
        wait_for(lambda: self.clock.snapshot()['state'] == 'armed')
        self.fake.fail = True
        wait_for(lambda: not self.clock.is_alive())
        snapshot = self.clock.snapshot()
        self.assertEqual(snapshot['state'], 'error')
        self.assertIn('disconnected', snapshot['error'])
        self.assertFalse(snapshot['stop_acknowledged'])

    def test_missing_protocol_is_reported_to_the_owner(self):
        with patch('esp32_sync.load_protocol', side_effect=FileNotFoundError('protocol missing')):
            self.clock.start()
            self.clock.join(timeout=2)
        self.assertEqual(self.clock.snapshot()['state'], 'error')
        self.assertIn('protocol missing', self.clock.snapshot()['error'])

    def test_queue_overflow_stops_instead_of_silently_dropping_edges(self):
        for n in range(512):
            self.clock.messages.put_nowait(('test', n))
        self.clock.start()
        wait_for(lambda: not self.clock.is_alive())
        self.assertIn('queue overflow', self.clock.snapshot()['error'])
        self.assertFalse(self.fake.active)
        self.assertTrue(self.clock.snapshot()['stop_acknowledged'])


class SyncEngineTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.intrinsic = make_workspace(self.root)
        self.engine = CaptureEngine(lambda *_: None)

    def tearDown(self):
        self.temp.cleanup()

    def test_readiness_requires_clock_events_and_camera_metadata(self):
        from rclpy.serialization import serialize_message
        source = DemoSource(self.intrinsic)
        engine = self.engine
        engine.intrinsic = source.intrinsic
        engine.state = 'running'
        status = dict(healthy=False, state='armed')
        engine.sync_clock = SimpleNamespace(snapshot=lambda: status)
        for _ in range(2):
            for topic, message in source.messages.items():
                engine._receive(topic, serialize_message(message))
        self.assertFalse(engine._snapshot()['ready'])
        status['healthy'] = True
        self.assertFalse(engine._snapshot()['ready'])
        engine.latest['/camera/meta'] = b'metadata'
        self.assertFalse(engine._snapshot()['ready'])  # ESP liveness alone is insufficient.
        engine.camera_mapper = SimpleNamespace(snapshot=lambda: dict(ready=True))
        engine.time_lock = SimpleNamespace(snapshot=lambda: dict(time_lock_verified=True))
        self.assertTrue(engine._snapshot()['ready'])
        status['healthy'] = False
        with self.assertRaisesRegex(RuntimeError, 'Wait for live'):
            engine._start_recording(self.root / 'not_created')
        self.assertFalse((self.root / 'not_created').exists())

    def test_finish_bag_boundary_before_stopping_pulses_and_drivers(self):
        order = []
        engine = self.engine
        clock = SimpleNamespace(snapshot=lambda: dict(state='stopped', stop_acknowledged=True),
                                stop=lambda: order.append('X_ACK') or True, messages=queue.Queue())
        writer = SimpleNamespace(path=self.root / 'bag', started=time.monotonic(), bytes=1, counts={})
        writer.close = lambda *a: order.append('BAG_CLOSED') or dict(complete=True, messages={}, duration_seconds=1)
        engine.sync_clock, engine.writer = clock, writer
        engine.process = SimpleNamespace(pid=1234567)
        with patch('sensor_capture_core.stop_process', side_effect=lambda p: order.append('DRIVERS_CLOSED')), \
                patch('sensor_capture_core.os.killpg'):
            engine._stop_sensors()
        self.assertEqual(order, ['BAG_CLOSED', 'X_ACK', 'DRIVERS_CLOSED'])
        self.assertTrue(engine.sync_status['stop_acknowledged'])

    def test_failed_clock_prevents_starting_sensor_processes(self):
        engine = self.engine
        engine.state = 'starting'
        engine.sync_clock = SimpleNamespace(snapshot=lambda: dict(state='error', error='USB missing'), messages=queue.Queue())
        engine.pending_launch = (['unused'], {})
        with patch('sensor_capture_core.subprocess.Popen') as launch:
            with self.assertRaisesRegex(RuntimeError, 'USB missing'):
                engine._poll_process()
            launch.assert_not_called()

    def test_stop_recording_keeps_clock_running(self):
        clock = unittest.mock.Mock()
        self.engine.sync_clock = clock
        self.engine._stop_recording()
        clock.stop.assert_not_called()

    def test_stop_cleanup_failure_still_stops_owned_sensor_processes(self):
        clock = unittest.mock.Mock()
        clock.stop.side_effect = RuntimeError('UART cleanup failed')
        self.engine.sync_clock = clock
        self.engine.process = SimpleNamespace(pid=1234567)
        with patch('sensor_capture_core.stop_process') as stop, patch('sensor_capture_core.os.killpg'):
            self.engine._stop_sensors()
        stop.assert_called_once()
        self.assertEqual(self.engine.state, 'stopped')
        self.assertIn('UART cleanup failed', self.engine.error)

    def test_sync_bag_records_evidence_topics_without_claiming_gps_lock(self):
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import TimeReference
        from std_msgs.msg import String
        from flir_camera_msgs.msg import ImageMetaData
        writer = BagSession(self.root / 'bags', sync_info=dict(state='running', session=42))
        try:
            for topic, message in DemoSource(self.intrinsic).messages.items():
                writer.write(topic, serialize_message(message))
            messages = {'/sync/pps': TimeReference(), '/sync/trigger': TimeReference(),
                        '/sync/status': String(data='{"state":"running"}'), '/camera/meta': ImageMetaData(),
                        '/sync/camera': String(data='{}'), '/livox/diagnostics': String(data='{}')}
            for topic, message in messages.items():
                writer.write(topic, serialize_message(message))
        finally:
            summary = writer.close()
        self.assertTrue(summary['complete'])
        self.assertEqual(set(summary['messages']), set(TOPICS) | set(SYNC_TOPICS))
        self.assertTrue(summary['hardware_triggered'])
        self.assertFalse(summary['hardware_synchronized'])
        self.assertFalse(summary['gps_lock_verified'])
        self.assertFalse(summary['camera_timestamp_remapped'])


class TriggerReadinessTests(unittest.TestCase):
    def valid(self):
        return '\n'.join([
            'setting AcquisitionControl/TriggerSelector to: FrameStart',
            'setting DigitalIOControl/LineSelector to: Line3',
            'setting DigitalIOControl/LineMode to: Input',
            'setting AcquisitionControl/TriggerSource to: Line3',
            'setting AcquisitionControl/TriggerActivation to: RisingEdge',
            'setting AcquisitionControl/AcquisitionFrameRateEnable to: 0',
            'setting AcquisitionControl/TriggerMode to: On',
            'camera driver node started up!',
        ])

    def test_no_arm_before_driver_acquisition_is_ready(self):
        self.assertFalse(camera_trigger_ready(self.valid().replace('camera driver node started up!', '')))
        self.assertTrue(camera_trigger_ready(self.valid()))

    def test_feature_write_failure_or_wrong_line_prevents_arm(self):
        with self.assertRaisesRegex(RuntimeError, 'failed'):
            camera_trigger_ready(self.valid() + '\nparam trigger_delay Spinnaker: OutOfRangeException')
        with self.assertRaisesRegex(RuntimeError, 'required Line3'):
            camera_trigger_ready(self.valid().replace('TriggerSource to: Line3', 'TriggerSource to: Software'))

    def test_trigger_enables_after_line_exposure_and_chunk_setup(self):
        import yaml
        data = yaml.safe_load(Path(__file__).with_name('blackfly_s_triggered.yaml').read_text())['parameters']
        names = [p['name'] for p in data]
        self.assertEqual(names[-1], 'trigger_mode_on')
        self.assertLess(names.index('trigger_mode'), names.index('line_selector'))
        for name in ('exposure_time', 'frame_rate_enable', 'chunk_enable_timestamp', 'chunk_enable_frame_id'):
            self.assertLess(names.index(name), names.index('trigger_mode_on'))


if __name__ == '__main__':
    unittest.main()
