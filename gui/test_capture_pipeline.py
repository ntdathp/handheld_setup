"""GUI association/recording integration with actual ROS serialization and MCAP."""
import json
import itertools
from pathlib import Path
import queue
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from flir_camera_msgs.msg import ImageMetaData
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image, CameraInfo, TimeReference
from std_msgs.msg import String

from sensor_capture_core import CaptureEngine, DemoSource, SYNC_TOPICS
from test_capture_gui import make_workspace
from trigger_timestamp import TriggerTimestampMapper
from ros_ingress import RosIngress
from async_bag_writer import RecorderError


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.engine = CaptureEngine(lambda *_: None)
        self.source = DemoSource(make_workspace(self.root))
        self.engine.intrinsic = self.source.intrinsic
        self.engine.state = 'running'
        self.engine.camera_mapper = TriggerTimestampMapper()
        self.sync = dict(healthy=True, state='running', best_q_rtt_us=6000, session=42)
        self.engine.sync_clock = SimpleNamespace(snapshot=lambda: self.sync, messages=queue.Queue())
        self.lock = dict(time_lock_verified=True, gps_lock_verified=True, ptp_lock_verified=False, source='GPS')
        self.engine.time_lock = SimpleNamespace(snapshot=lambda: self.lock)
        self.epoch = time.time_ns() - 200_000_000
        self.outputs = []

    def tearDown(self):
        self.engine._stop_recording()
        self.temp.cleanup()

    def frame_messages(self, index):
        trigger_ns = self.epoch + index * 100_000_000
        original_ns = trigger_ns + 52_000_000
        meta = ImageMetaData(camera_time=100_000_000_000 + index * 100_000_000 + 10_040_000,
                             exposure_time=10000, max_exposure_time=90000, gain=12.,
                             camera_frame_id=index + 10, acquisition_id=1,
                             camera_latch_ns=99_000_000_000,
                             host_latch_before_ns=self.epoch - 1_001_000_000,
                             host_latch_after_ns=self.epoch - 999_000_000,
                             trigger_delay_us=40.)
        messages = [('/camera/image_raw', self.source.messages['/camera/image_raw']),
                    ('/camera/camera_info', self.source.messages['/camera/camera_info']),
                    ('/camera/meta', meta)]
        serialized = []
        for topic, message in messages:
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(original_ns, 10**9)
            serialized.append((topic, serialize_message(message)))
        return serialized

    def frame(self, index, reverse=False, only_topics=None, received_ns=None):
        trigger_ns = self.epoch + index * 100_000_000
        self.engine.camera_mapper.add_trigger(42, index, trigger_ns, uncertainty_ns=4_500_000)
        messages = self.frame_messages(index)
        if reverse:
            messages.reverse()
        for topic, payload in messages:
            if only_topics is None or topic in only_topics:
                self.engine._receive(topic, payload, received_ns)
        return trigger_ns + 5_040_000

    def ready(self):
        self.frame(0)
        self.frame(1, reverse=True)
        for _ in range(2):
            for topic in ('/livox/points', '/livox/imu'):
                self.engine._receive(topic, serialize_message(self.source.messages[topic]))
        for topic in ('/sync/pps', '/sync/trigger'):
            self.engine.latest[topic] = serialize_message(TimeReference())
        for topic in ('/sync/status', '/livox/diagnostics'):
            self.engine.latest[topic] = serialize_message(String(data='{}'))
        self.assertTrue(self.engine._snapshot()['ready'])

    def test_all_three_camera_headers_use_exposure_midpoint_and_keep_provenance(self):
        expected = self.frame(0, reverse=True)
        for topic, cls in [('/camera/image_raw', Image), ('/camera/camera_info', CameraInfo),
                           ('/camera/meta', ImageMetaData)]:
            message = deserialize_message(self.engine.latest[topic], cls)
            self.assertEqual(message.header.stamp.sec * 10**9 + message.header.stamp.nanosec, expected)
        mapping = json.loads(deserialize_message(self.engine.latest['/sync/camera'], String).data)
        self.assertEqual(mapping['original_header_ns'], self.epoch + 52_000_000)
        self.assertEqual(mapping['timestamp_reference'], 'end')

    def test_real_bag_records_mapping_and_becomes_partial_on_lock_loss(self):
        self.ready()
        self.engine._start_recording(self.root / 'bags')
        self.frame(2)
        for topic in ('/livox/points', '/livox/imu'):
            self.engine._receive(topic, serialize_message(self.source.messages[topic]))
        self.lock['time_lock_verified'] = False
        self.engine._check_recording_health()
        summary = self.engine.last_summary
        self.assertFalse(summary['complete'])
        self.assertFalse(summary['hardware_synchronized'])
        self.assertEqual(summary['stop_reason'], 'time_lock_lost')
        self.assertEqual(set(summary['messages']), set(SYNC_TOPICS) | set(self.source.messages))
        self.assertGreater(summary['messages']['/sync/camera'], 0)
        self.assertFalse(summary['recorder']['error'])

    def test_esp32_fault_at_stop_invalidates_hardware_sync_claim(self):
        self.ready()
        self.engine._start_recording(self.root / 'bags')
        self.sync.update(healthy=False, state='error', error='ESP32 timer fault')
        self.engine._stop_recording()
        summary = self.engine.last_summary
        self.assertFalse(summary['complete'])
        self.assertFalse(summary['hardware_synchronized'])
        self.assertIn('esp32_health_lost_at_stop', summary['stop_reason'])

    def test_recorder_is_not_opened_without_verified_lock(self):
        self.ready()
        self.lock['time_lock_verified'] = False
        with self.assertRaisesRegex(RuntimeError, 'Wait for live'):
            self.engine._start_recording(self.root / 'must_not_exist')
        self.assertFalse((self.root / 'must_not_exist').exists())

    def test_mapping_loss_clears_claim_and_finalizes_partial(self):
        self.ready()
        self.engine._start_recording(self.root / 'bags')
        self.engine.camera_mapper.error = 'ambiguous trigger'
        self.engine._check_recording_health()
        self.assertFalse(self.engine.last_summary['complete'])
        self.assertFalse(self.engine.last_summary['camera_timestamp_remapped'])

    def populated_recording(self):
        self.ready()
        self.engine._start_recording(self.root / 'bags')
        self.frame(2)
        self.engine._receive('/livox/points', serialize_message(self.source.messages['/livox/points']))

    def test_stop_drains_queued_imu_before_cutoff_and_excludes_later_receipt(self):
        self.populated_recording()
        self.engine.ingress = RosIngress()
        cutoff = time.time_ns()
        raw = serialize_message(self.source.messages['/livox/imu'])
        self.engine.ingress.put('/livox/imu', raw, cutoff - 1)
        self.engine.ingress.put('/livox/imu', raw, cutoff + 1)
        with patch('sensor_capture_core.time.time_ns', return_value=cutoff):
            self.engine._stop_recording()
        summary = self.engine.last_summary
        self.assertTrue(summary['complete'])
        self.assertEqual(summary['messages']['/livox/imu'], 1)
        self.assertEqual(summary['stop_boundary']['receive_cutoff_unix_ns'], cutoff)
        self.assertEqual(summary['stop_boundary']['excluded_after_cutoff']['/livox/imu'], 1)
        self.assertEqual(summary['stop_boundary']['pending_precutoff_messages'], 0)

    def test_late_metadata_completes_precutoff_image_and_provenance_as_one_frame(self):
        self.populated_recording()
        self.engine._receive('/livox/imu', serialize_message(self.source.messages['/livox/imu']))
        self.engine.ingress = RosIngress()
        cutoff = time.time_ns()
        self.frame(3, only_topics={'/camera/image_raw'}, received_ns=cutoff - 1)
        delayed = [(topic, raw) for topic, raw in self.frame_messages(3) if topic != '/camera/image_raw']
        def metadata_arrives():
            time.sleep(.01)
            for topic, raw in delayed:
                self.engine.ingress.put(topic, raw, cutoff + 1)
        producer = threading.Thread(target=metadata_arrives)
        producer.start()
        clock = itertools.chain([cutoff], itertools.repeat(cutoff + 100_000_000))
        with patch('sensor_capture_core.time.time_ns', side_effect=clock):
            self.engine._stop_recording()
        producer.join(1)
        summary = self.engine.last_summary
        self.assertTrue(summary['complete'])
        self.assertEqual(summary['messages']['/camera/image_raw'], 2)
        self.assertEqual(summary['messages']['/sync/camera'], 3)  # initial snapshot + two images
        self.assertEqual(summary['stop_boundary']['pending_precutoff_camera_frames'], [])
        self.assertNotIn('/camera/meta', summary['stop_boundary']['excluded_after_cutoff'])

    def test_queued_lock_loss_is_checked_before_successful_finalization(self):
        self.populated_recording()
        self.engine._receive('/livox/imu', serialize_message(self.source.messages['/livox/imu']))
        self.engine.ingress = RosIngress()
        self.engine.time_lock.observe = lambda _: self.lock.update(time_lock_verified=False)
        cutoff = time.time_ns()
        self.engine.ingress.put('/livox/diagnostics', serialize_message(String(data='{}')), cutoff - 1)
        with patch('sensor_capture_core.time.time_ns', return_value=cutoff):
            self.engine._stop_recording()
        self.assertFalse(self.engine.last_summary['complete'])
        self.assertFalse(self.engine.last_summary['hardware_synchronized'])
        self.assertIn('time_lock_lost_at_stop', self.engine.last_summary['stop_reason'])

    def test_postcutoff_lock_loss_does_not_invalidate_finished_recording(self):
        self.populated_recording()
        self.engine._receive('/livox/imu', serialize_message(self.source.messages['/livox/imu']))
        self.engine.ingress = RosIngress()
        self.engine.time_lock.observe = lambda _: self.lock.update(time_lock_verified=False)
        cutoff = time.time_ns()
        self.engine.ingress.put('/livox/diagnostics', serialize_message(String(data='{}')), cutoff + 1)
        with patch('sensor_capture_core.time.time_ns', return_value=cutoff):
            self.engine._stop_recording()
        self.assertTrue(self.engine.last_summary['complete'])
        self.assertTrue(self.engine.last_summary['hardware_synchronized'])

    def test_unfinished_precutoff_image_makes_bounded_stop_partial(self):
        self.populated_recording()
        self.engine._receive('/livox/imu', serialize_message(self.source.messages['/livox/imu']))
        self.frame(3, only_topics={'/camera/image_raw'})
        started = time.monotonic()
        self.engine._stop_recording()
        self.assertLess(time.monotonic() - started, 2)
        summary = self.engine.last_summary
        self.assertFalse(summary['complete'])
        self.assertEqual(len(summary['stop_boundary']['pending_precutoff_camera_frames']), 1)
        self.assertIsNone(self.engine.writer)

    def test_reentrant_enqueue_error_during_stop_still_closes_writer_once(self):
        self.populated_recording()
        self.engine._receive('/livox/imu', serialize_message(self.source.messages['/livox/imu']))
        self.engine.ingress = RosIngress()
        self.engine.ingress.put('/livox/imu', serialize_message(self.source.messages['/livox/imu']), time.time_ns())
        writer = self.engine.writer
        writer.close = Mock(wraps=writer.close)
        writer.write = Mock(side_effect=RecorderError('queue poisoned'))
        self.engine._stop_recording()
        writer.close.assert_called_once()
        self.assertFalse(writer._thread.is_alive())
        self.assertFalse(self.engine.last_summary['complete'])
        self.assertIn('queue poisoned', self.engine.last_summary['stop_reason'])
        self.assertIsNone(self.engine.writer)


if __name__ == '__main__': unittest.main()
