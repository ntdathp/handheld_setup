import collections
from pathlib import Path
import threading
import time
import unittest

from async_bag_writer import AsyncBagWriter, RecorderBackpressure, RecorderError
from imu_monitor import ImuMonitor
from ros_ingress import IngressOverflow, RosIngress


class FakeSession:
    def __init__(self, blocked=None, fail=False):
        self.owner = threading.get_ident()
        self.blocked = blocked
        self.fail = fail
        self.entered = threading.Event()
        self.rows = []
        self.path = Path("/tmp/test-bag")
        self.storage = "fake"
        self.started = time.monotonic()
        self.topics = {"/imu": "Imu", "/image": "Image"}
        self.summary = {}

    def write(self, topic, payload, timestamp):
        assert threading.get_ident() == self.owner
        self.entered.set()
        if self.blocked:
            if not self.blocked.wait(2):
                raise RuntimeError("Test did not release fake disk")
        if self.fail:
            raise OSError("disk full")
        self.rows.append((topic, payload, timestamp))

    def close(self, reason, complete):
        assert threading.get_ident() == self.owner
        self.summary.update(complete=complete, stop_reason=reason)
        return self.summary


class AsyncWriterTests(unittest.TestCase):
    def test_one_owner_fifo_timestamp_and_close_drains(self):
        made = []
        writer = AsyncBagWriter(lambda: made.append(FakeSession()) or made[0])
        mutable = bytearray(b"first")
        writer.write("/imu", mutable, 5)
        mutable[0] = ord("X")
        writer.write("/image", b"second", 6)
        writer.update_summary(hardware_synchronized=True)
        result = writer.close()
        self.assertEqual(made[0].rows, [("/imu", b"first", 5), ("/image", b"second", 6)])
        self.assertNotEqual(made[0].owner, threading.get_ident())
        self.assertTrue(result["complete"])
        self.assertTrue(result["hardware_synchronized"])
        self.assertEqual(result["recorder"]["written_messages"], {"/imu": 1, "/image": 1})
        self.assertEqual(result, writer.close())
        with self.assertRaises(RecorderError):
            writer.write("/imu", b"closed")

    def test_disk_block_does_not_block_receive_and_overflow_is_partial(self):
        release = threading.Event()
        made = []
        writer = AsyncBagWriter(lambda: made.append(FakeSession(release)) or made[0],
                                max_queue_bytes=8, max_queue_messages=10)
        try:
            writer.write("/image", b"1234", 1)
            self.assertTrue(made[0].entered.wait(1))
            writer.write("/imu", b"1234", 2)
            with self.assertRaises(RecorderBackpressure):
                writer.write("/imu", b"1", 3)
            self.assertEqual(writer.snapshot()["queue_bytes"], 8)
        finally:
            release.set()
            result = writer.close()
        self.assertFalse(result["complete"])
        self.assertIn("queue full", result["stop_reason"])
        self.assertEqual(len(made[0].rows), 2)
        self.assertEqual(result["recorder"]["abandoned_messages"], {})

    def test_message_limit_includes_inflight_and_close_waits_for_flush(self):
        release = threading.Event()
        made = []
        writer = AsyncBagWriter(lambda: made.append(FakeSession(release)) or made[0],
                                max_queue_bytes=100, max_queue_messages=1)
        writer.write("/imu", b"x", 1)
        self.assertTrue(made[0].entered.wait(1))
        with self.assertRaises(RecorderBackpressure):
            writer.write("/imu", b"x", 2)
        results = []
        closer = threading.Thread(target=lambda: results.append(writer.close()))
        closer.start()
        self.assertTrue(closer.is_alive())
        release.set()
        closer.join(1)
        self.assertFalse(closer.is_alive())
        self.assertFalse(results[0]["complete"])

    def test_async_io_failure_exposed_and_not_retried(self):
        made = []
        writer = AsyncBagWriter(lambda: made.append(FakeSession(fail=True)) or made[0])
        writer.write("/imu", b"x", 1)
        self.assertTrue(made[0].entered.wait(1))
        # close synchronizes failure propagation without a timing-sensitive sleep.
        result = writer.close()
        with self.assertRaisesRegex(RecorderError, "disk full"):
            writer.raise_if_failed()
        self.assertFalse(result["complete"])
        self.assertEqual(result["recorder"]["abandoned_messages"], {"/imu": 1})
        self.assertEqual(made[0].rows, [])

    def test_factory_failure_does_not_leave_thread_running(self):
        def fail():
            raise OSError("permission denied")
        with self.assertRaisesRegex(RecorderError, "permission denied"):
            AsyncBagWriter(fail)


class IngressTests(unittest.TestCase):
    def test_order_immutable_payload_and_byte_accounting(self):
        ingress = RosIngress(max_queue_bytes=8, max_queue_messages=3)
        mutable = bytearray(b"first")
        self.assertTrue(ingress.put("/image", mutable, 2))
        mutable[0] = ord("X")
        self.assertTrue(ingress.put("/imu", b"x", 3))
        self.assertEqual(ingress.drain(1), [("/image", b"first", 2)])
        self.assertEqual(ingress.snapshot()["queue_bytes"], 1)
        self.assertEqual(ingress.get_nowait(), ("/imu", b"x", 3))

    def test_overflow_is_persistent_and_records_rejected_messages(self):
        for limits in ({"max_queue_bytes": 1}, {"max_queue_messages": 1}):
            with self.subTest(limits=limits):
                ingress = RosIngress(**limits)
                self.assertTrue(ingress.put("/imu", b"x", 1))
                self.assertFalse(ingress.put("/imu", b"x", 2))
                self.assertEqual(len(ingress.drain()), 1)
                self.assertFalse(ingress.put("/imu", b"x", 3))
                with self.assertRaises(IngressOverflow):
                    ingress.raise_if_failed()
                self.assertEqual(ingress.snapshot()["rejected_messages"], {"/imu": 2})

    def test_quarter_second_consumer_stall_keeps_all_200hz_imu_and_large_images(self):
        # Deterministic 0.25s stall: five-deep DDS loses45 of50 IMU samples.
        # Ingress on a separate receiver thread retains the complete burst.
        ingress = RosIngress()
        shallow_dds = collections.deque(maxlen=5)
        image = bytes(5_013_504)
        for i in range(50):
            shallow_dds.append(i)
            self.assertTrue(ingress.put("/imu", bytes(300), i * 5_000_000))
            if i % 20 == 0:
                self.assertTrue(ingress.put("/image", image, i * 5_000_000))
        received = ingress.drain()
        self.assertEqual(sum(row[0] == "/imu" for row in received), 50)
        self.assertEqual(len(shallow_dds), 5)
        self.assertEqual(ingress.snapshot()["queue_bytes"], 0)


class ImuMonitorTests(unittest.TestCase):
    def test_device_jitter_does_not_become_packet_loss(self):
        monitor = ImuMonitor()
        header = 1_000_000_000
        for i in range(101):
            monitor.observe(header, i * 5_000_000)
            header += 4_200_000 if i % 2 == 0 else 5_800_000
        result = monitor.snapshot(500_000_000)
        self.assertAlmostEqual(result["header_rate_hz"], 200)
        self.assertEqual(result["gaps_over_threshold"], 0)
        self.assertEqual(result["nominal_missing_estimate"], 0)

    def test_gap_and_time_reversal_are_visible(self):
        monitor = ImuMonitor()
        for header, receive in [(0, 0), (5_000_000, 5_000_000), (30_000_000, 30_000_000),
                                (30_000_000, 31_000_000), (20_000_000, 32_000_000)]:
            monitor.observe(header, receive)
        result = monitor.snapshot(32_000_000)
        self.assertEqual(result["gaps_over_threshold"], 1)
        self.assertEqual(result["max_gap_ms"], 25)
        self.assertEqual(result["nominal_missing_estimate"], 4)
        self.assertEqual(result["duplicate_timestamps"], 1)
        self.assertEqual(result["nonmonotonic_timestamps"], 1)


if __name__ == "__main__":
    unittest.main()
