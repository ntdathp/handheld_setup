#!/usr/bin/env python3
"""Log kernel GPIO edge timestamps without opening USB serial or changing ROS.

--line is a Linux GPIO line offset, NOT an ESP32 GPIO or header pin number.
The caller must verify the chip, line and pinmux before connecting the signal.
This requests input edge detection only; it never drives the line.
"""
import argparse
from contextlib import closing, nullcontext
import csv
from dataclasses import dataclass
import math
import platform
import re
import sys
import time


@dataclass
class Edge:
    kind: str
    ns: int
    sequence: object = None


class V2Reader:
    clock = "monotonic"
    api = "libgpiod v2"

    def __init__(self, module, chip, offset):
        self.module = module
        settings = module.LineSettings(direction=module.line.Direction.INPUT,
                                       edge_detection=module.line.Edge.BOTH,
                                       event_clock=module.line.Clock.MONOTONIC)
        self.request = module.request_lines(chip, consumer="trigger-edge-diagnostic",
                                            config={offset: settings})

    def read(self, timeout):
        if not self.request.wait_edge_events(timeout=timeout):
            return []
        rising = self.module.EdgeEvent.Type.RISING_EDGE
        return [Edge("rising" if event.event_type == rising else "falling",
                     event.timestamp_ns, event.line_seqno)
                for event in self.request.read_edge_events(max_events=64)]

    def close(self):
        self.request.release()


class V1Reader:
    api = "libgpiod v1"

    def __init__(self, module, chip, offset, clock):
        self.module, self.clock = module, clock
        self.chip = module.Chip(chip)
        try:
            self.line = self.chip.get_line(offset)
            self.line.request(consumer="trigger-edge-diagnostic",
                              type=module.LINE_REQ_EV_BOTH_EDGES)
        except BaseException:
            self.chip.close()
            raise

    def read(self, timeout):
        nanos = max(1, int(timeout * 1_000_000_000))
        if not self.line.event_wait(sec=nanos // 1_000_000_000,
                                    nsec=nanos % 1_000_000_000):
            return []
        event = self.line.event_read()
        kind = "rising" if event.type == self.module.LineEvent.RISING_EDGE else "falling"
        return [Edge(kind, event.sec * 1_000_000_000 + event.nsec)]

    def close(self):
        try:
            self.line.release()
        finally:
            self.chip.close()


def open_reader(module, chip, offset, v1_clock=None):
    if hasattr(module, "request_lines") and hasattr(module, "LineSettings"):
        return V2Reader(module, chip, offset)
    if hasattr(module, "Chip") and hasattr(module, "LINE_REQ_EV_BOTH_EDGES"):
        if v1_clock is None:
            version = re.match(r"(\d+)\.(\d+)", platform.release())
            if not version:
                raise ValueError("Cannot determine v1 event clock; pass --v1-event-clock")
            v1_clock = "monotonic" if tuple(map(int, version.groups())) >= (5, 7) else "realtime"
        return V1Reader(module, chip, offset, v1_clock)
    raise ValueError("Unsupported gpiod module; install official libgpiod Python bindings")


class Measurements:
    def __init__(self):
        self.count = 0
        self.mean = self.m2 = 0.0
        self.minimum = self.maximum = None

    def add(self, value):
        self.count += 1
        delta = value - self.mean
        self.mean += delta / self.count
        self.m2 += delta * (value - self.mean)
        self.minimum = value if self.minimum is None else min(self.minimum, value)
        self.maximum = value if self.maximum is None else max(self.maximum, value)

    def describe(self, expected):
        if not self.count:
            return "no complete samples"
        deviation = math.sqrt(self.m2 / self.count)
        max_error = max(abs(self.minimum - expected), abs(self.maximum - expected))
        return (f"n={self.count}, mean={self.mean / 1e6:.6f} ms, "
                f"std={deviation / 1e3:.3f} us, "
                f"min/max={self.minimum / 1e6:.6f}/{self.maximum / 1e6:.6f} ms, "
                f"max |error|={max_error / 1e3:.3f} us")


class Statistics:
    def __init__(self):
        self.edges = self.rises = self.falls = self.sequence_gaps = self.anomalies = 0
        self.last_event = self.last_rise = self.pending_rise = self.last_sequence = None
        self.periods, self.highs = Measurements(), Measurements()
        self.interrupted = False

    def add(self, edge):
        self.edges += 1
        # A fresh v2 line request starts at sequence 1, including events lost
        # before the first successful read. v1 supplies no sequence counter.
        gap = (edge.sequence - (self.last_sequence or 0) - 1
               if edge.sequence is not None else 0)
        if edge.sequence is not None:
            self.last_sequence = edge.sequence
        if gap > 0:
            self.sequence_gaps += gap
            self.last_rise = self.pending_rise = None
        previous = self.last_event
        self.last_event = edge
        if gap < 0 or (previous and (edge.ns <= previous.ns or edge.kind == previous.kind)):
            self.anomalies += 1
            self.last_rise = self.pending_rise = None
        period = high = None
        if edge.kind == "rising":
            self.rises += 1
            if self.last_rise is not None:
                period = edge.ns - self.last_rise
                self.periods.add(period)
            self.last_rise = self.pending_rise = edge.ns
        else:
            self.falls += 1
            if self.pending_rise is not None:
                high = edge.ns - self.pending_rise
                self.highs.add(high)
            self.pending_rise = None
        return period, high, gap


def capture(reader, duration, stream, period_ns, high_ns, monotonic=time.monotonic):
    stats = Statistics()
    writer = csv.writer(stream)
    writer.writerow(["edge", "timestamp_ns", "clock", "line_sequence", "sequence_gap",
                     "rise_period_ns", "period_error_ns", "high_width_ns", "high_error_ns"])
    deadline = monotonic() + duration
    try:
        while True:
            remaining = deadline - monotonic()
            if remaining <= 0:
                break
            for edge in reader.read(min(0.25, remaining)):
                period, high, gap = stats.add(edge)
                writer.writerow([edge.kind, edge.ns, reader.clock, edge.sequence, gap,
                                 period, None if period is None else period - period_ns,
                                 high, None if high is None else high - high_ns])
    except KeyboardInterrupt:
        stats.interrupted = True
    return stats


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return number


def nonnegative(value):
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError("must be a nonnegative GPIO line offset")
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--chip", required=True, help="verified GPIO chip path, e.g. /dev/gpiochip0")
    parser.add_argument("--line", required=True, type=nonnegative, help="verified line offset, not header pin 29")
    parser.add_argument("--duration", type=positive, default=10.0, help="capture seconds (default: 10)")
    parser.add_argument("--period-ms", type=positive, default=100.0)
    parser.add_argument("--high-ms", type=positive, default=1.0)
    parser.add_argument("--output", help="new CSV file; defaults to stdout")
    parser.add_argument("--v1-event-clock", choices=("monotonic", "realtime"),
                        help="override kernel-version clock inference for a vendor v1 GPIO ABI")
    args = parser.parse_args(argv)
    try:
        import gpiod
    except ImportError:
        print("ERROR: install official bindings: sudo apt install python3-libgpiod gpiod", file=sys.stderr)
        return 1
    period_ns, high_ns = args.period_ms * 1e6, args.high_ms * 1e6
    try:
        with closing(open_reader(gpiod, args.chip, args.line, args.v1_event_clock)) as reader:
            print(f"{reader.api}: {args.chip} line {args.line}; kernel {reader.clock} timestamps. "
                  "Start/keep ARM and heartbeats using the existing controller.", file=sys.stderr)
            if reader.api.endswith("v1"):
                print("v1 event clock inferred from Linux version unless overridden; "
                      "v1 buffer loss has no sequence counter.", file=sys.stderr)
            destination = open(args.output, "x", newline="") if args.output else nullcontext(sys.stdout)
            with destination as stream:
                stats = capture(reader, args.duration, stream, period_ns, high_ns)
    except (OSError, ValueError, AttributeError) as error:
        print(f"ERROR: {error}. Verify permissions, chip/offset, free input line and BSP pinmux.", file=sys.stderr)
        return 1
    print(f"Edges={stats.edges} (rise={stats.rises}, fall={stats.falls}); "
          f"sequence gaps={stats.sequence_gaps}; ordering/alternation anomalies={stats.anomalies}", file=sys.stderr)
    print("Rise periods: " + stats.periods.describe(period_ns), file=sys.stderr)
    print("High widths: " + stats.highs.describe(high_ns), file=sys.stderr)
    print("Kernel IRQ timestamp variation includes input/IRQ latency; this is not an oscilloscope, "
          "UTC timestamp source or proof of lossless edges.", file=sys.stderr)
    if not stats.periods.count or not stats.highs.count:
        print("ERROR: insufficient edges; check ARM/heartbeat, wiring and pinmux.", file=sys.stderr)
        return 1
    if stats.sequence_gaps or stats.anomalies:
        print("ERROR: incomplete/discontinuous edge capture; inspect CSV before using its statistics.", file=sys.stderr)
        return 1
    return 130 if stats.interrupted else 0


if __name__ == "__main__":
    sys.exit(main())
