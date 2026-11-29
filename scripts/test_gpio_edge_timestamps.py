"""Hardware-free checks for GPIO ABI adapters and timestamp accounting."""
import contextlib
import csv
import io
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import gpio_edge_timestamps as diagnostic


class FakeV1Line:
    def __init__(self, failure=False):
        self.failure, self.released = failure, False

    def request(self, **kwargs):
        self.request_args = kwargs
        if self.failure:
            raise OSError("busy")

    def event_wait(self, **kwargs):
        self.wait_args = kwargs
        return True

    def event_read(self):
        return NS(type=11, sec=2, nsec=123)

    def release(self):
        self.released = True


class FakeV1Chip:
    def __init__(self, line):
        self.line, self.closed = line, False

    def get_line(self, offset):
        self.offset = offset
        return self.line

    def close(self):
        self.closed = True


class FakeCaptureReader:
    clock = "monotonic"
    api = "test"

    def __init__(self, batches=(), interrupt=False):
        self.batches = list(batches)
        self.now = 0.0
        self.closed = False
        self.interrupt = interrupt

    def read(self, timeout):
        self.now += timeout
        if self.batches:
            return self.batches.pop(0)
        if self.interrupt:
            raise KeyboardInterrupt
        return []

    def close(self):
        self.closed = True


class DiagnosticTests(unittest.TestCase):
    def test_v1_requests_both_edges_and_closes_line_and_chip(self):
        line = FakeV1Line()
        chip = FakeV1Chip(line)
        module = NS(Chip=lambda path: chip, LINE_REQ_EV_BOTH_EDGES=7,
                    LineEvent=NS(RISING_EDGE=11))
        with patch.object(diagnostic.platform, "release", return_value="5.10.120-tegra"):
            reader = diagnostic.open_reader(module, "/dev/gpiochip0", 105)
        self.assertEqual(reader.clock, "monotonic")
        self.assertEqual(chip.offset, 105)
        self.assertEqual(line.request_args["type"], 7)
        self.assertEqual(reader.read(0.125), [diagnostic.Edge("rising", 2_000_000_123)])
        self.assertEqual(line.wait_args, {"sec": 0, "nsec": 125_000_000})
        reader.close()
        self.assertTrue(line.released and chip.closed)

    def test_v1_failed_request_closes_chip_without_stealing_line(self):
        line = FakeV1Line(failure=True)
        chip = FakeV1Chip(line)
        module = NS(Chip=lambda path: chip, LINE_REQ_EV_BOTH_EDGES=7)
        with self.assertRaises(OSError):
            diagnostic.open_reader(module, "/dev/gpiochip0", 105, "monotonic")
        self.assertTrue(chip.closed)
        self.assertFalse(line.released)

    def test_v1_old_kernel_clock_and_vendor_override(self):
        module = NS(Chip=lambda path: FakeV1Chip(FakeV1Line()), LINE_REQ_EV_BOTH_EDGES=7)
        with patch.object(diagnostic.platform, "release", return_value="4.9.0-tegra"):
            with contextlib.closing(diagnostic.open_reader(module, "chip", 105)) as reader:
                self.assertEqual(reader.clock, "realtime")
            with contextlib.closing(diagnostic.open_reader(module, "chip", 105, "monotonic")) as reader:
                self.assertEqual(reader.clock, "monotonic")

    def test_v2_explicit_input_monotonic_and_batch_sequence(self):
        calls = {}
        request = NS(wait_edge_events=lambda **kwargs: calls.update(wait=kwargs) or True,
                     read_edge_events=lambda **kwargs: [NS(event_type=1, timestamp_ns=123, line_seqno=6),
                                                        NS(event_type=2, timestamp_ns=456, line_seqno=7)],
                     release=lambda: calls.update(released=True))
        def request_lines(path, **kwargs):
            calls.update(path=path, request=kwargs)
            return request
        module = NS(request_lines=request_lines, LineSettings=lambda **kwargs: kwargs,
                    line=NS(Direction=NS(INPUT=1), Edge=NS(BOTH=2), Clock=NS(MONOTONIC=3)),
                    EdgeEvent=NS(Type=NS(RISING_EDGE=1)))
        with contextlib.closing(diagnostic.open_reader(module, "/dev/gpiochip1", 105)) as reader:
            self.assertEqual(reader.read(0.25), [diagnostic.Edge("rising", 123, 6),
                                               diagnostic.Edge("falling", 456, 7)])
        settings = calls["request"]["config"][105]
        self.assertEqual(settings, {"direction": 1, "edge_detection": 2, "event_clock": 3})
        self.assertEqual(calls["wait"], {"timeout": 0.25})
        self.assertTrue(calls["released"])

    def test_no_events_still_finishes_at_duration(self):
        reader, stream = FakeCaptureReader(), io.StringIO()
        stats = diagnostic.capture(reader, 0.6, stream, 100_000_000, 1_000_000,
                                   monotonic=lambda: reader.now)
        self.assertEqual(stats.edges, 0)
        self.assertAlmostEqual(reader.now, 0.6)
        self.assertEqual(len(stream.getvalue().splitlines()), 1)

    def test_periods_high_widths_and_csv_use_kernel_timestamps(self):
        batches = [[diagnostic.Edge("falling", 500_000)],
                   [diagnostic.Edge("rising", 10_000_000), diagnostic.Edge("falling", 11_002_000)],
                   [diagnostic.Edge("rising", 110_003_000), diagnostic.Edge("falling", 111_003_000)]]
        reader, stream = FakeCaptureReader(batches), io.StringIO()
        stats = diagnostic.capture(reader, 1, stream, 100_000_000, 1_000_000,
                                   monotonic=lambda: reader.now)
        self.assertEqual(stats.periods.count, 1)
        self.assertEqual(stats.periods.mean, 100_003_000)
        self.assertEqual(stats.highs.count, 2)
        self.assertEqual(stats.highs.mean, 1_001_000)
        rows = list(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual(rows[-2]["period_error_ns"], "3000")
        self.assertEqual(rows[2]["high_error_ns"], "2000")
        self.assertEqual(stats.anomalies, 0)

    def test_gap_and_malformed_order_do_not_create_false_width(self):
        stats = diagnostic.Statistics()
        stats.add(diagnostic.Edge("rising", 100, 1))
        stats.add(diagnostic.Edge("falling", 200, 3))
        self.assertEqual(stats.sequence_gaps, 1)
        self.assertEqual(stats.highs.count, 0)
        stats.add(diagnostic.Edge("rising", 300, 4))
        stats.add(diagnostic.Edge("rising", 400, 5))
        stats.add(diagnostic.Edge("falling", 350, 6))
        self.assertEqual(stats.anomalies, 2)
        self.assertEqual(stats.highs.count, 0)

    def test_v2_initial_gap_and_repeated_sequence_are_detected(self):
        stats = diagnostic.Statistics()
        stats.add(diagnostic.Edge("rising", 100, 4))
        self.assertEqual(stats.sequence_gaps, 3)
        stats.add(diagnostic.Edge("falling", 200, 4))
        self.assertEqual(stats.anomalies, 1)
        self.assertEqual(stats.highs.count, 0)

    def test_ctrl_c_preserves_partial_summary(self):
        reader = FakeCaptureReader([[diagnostic.Edge("rising", 123)]], interrupt=True)
        stats = diagnostic.capture(reader, 10, io.StringIO(), 100_000_000, 1_000_000,
                                   monotonic=lambda: reader.now)
        self.assertTrue(stats.interrupted)
        self.assertEqual(stats.edges, 1)

    def test_main_closes_request_and_fails_on_no_edges(self):
        reader = FakeCaptureReader()
        def run_capture(*args):
            return diagnostic.Statistics()
        with patch.dict(sys.modules, {"gpiod": NS()}), \
                patch.object(diagnostic, "open_reader", return_value=reader), \
                patch.object(diagnostic, "capture", side_effect=run_capture), \
                contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            result = diagnostic.main(["--chip", "/dev/gpiochip0", "--line", "105"])
        self.assertEqual(result, 1)
        self.assertTrue(reader.closed)

    def test_rejects_invalid_duration_and_missing_line(self):
        for argv in (["--chip", "chip"], ["--chip", "chip", "--line", "-1"],
                     ["--chip", "chip", "--line", "105", "--duration", "nan"]):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    diagnostic.main(argv)
                self.assertEqual(error.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
