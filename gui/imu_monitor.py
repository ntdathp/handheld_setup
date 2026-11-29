"""Sensor-header IMU continuity evidence, independent of receive-loop speed."""
import collections
import threading
import time


class ImuMonitor:
    def __init__(self, nominal_hz=200.0, gap_threshold_ms=10.0, window_seconds=5.0):
        if nominal_hz <= 0 or gap_threshold_ms <= 0 or window_seconds <= 0:
            raise ValueError("IMU monitor parameters must be positive")
        self.nominal_period_ns = round(1e9 / nominal_hz)
        self.gap_threshold_ns = round(gap_threshold_ms * 1e6)
        self.window_ns = round(window_seconds * 1e9)
        self._lock = threading.Lock()
        self._samples = collections.deque(maxlen=10000)
        self._count = self._gaps = self._missing = self._nonmonotonic = self._duplicates = 0
        self._negative = 0
        self._first = self._last = self._received = None
        self._max_gap_ns = 0

    def observe(self, header_ns, received_ns=None):
        header_ns = int(header_ns)
        received_ns = time.monotonic_ns() if received_ns is None else int(received_ns)
        with self._lock:
            self._count += 1
            self._negative += header_ns < 0
            self._received = received_ns
            if self._first is None:
                self._first = header_ns
            if self._last is not None:
                dt = header_ns - self._last
                if dt == 0:
                    self._duplicates += 1
                elif dt < 0:
                    self._nonmonotonic += 1
                    self._samples.clear()
                elif dt > self.gap_threshold_ns:
                    self._gaps += 1
                    self._max_gap_ns = max(self._max_gap_ns, dt)
                    # An estimate against nominal cadence, NOT a UDP loss count.
                    self._missing += max(0, round(dt / self.nominal_period_ns) - 1)
            self._last = header_ns
            self._samples.append((received_ns, header_ns))
            self._trim(received_ns)

    def _trim(self, now_ns):
        while self._samples and self._samples[0][0] < now_ns - self.window_ns:
            self._samples.popleft()

    def snapshot(self, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else int(now_ns)
        with self._lock:
            self._trim(now_ns)
            samples = self._samples
            header_span = samples[-1][1] - samples[0][1] if len(samples) > 1 else 0
            receive_span = samples[-1][0] - samples[0][0] if len(samples) > 1 else 0
            return dict(count=self._count,
                        header_rate_hz=(len(samples) - 1) * 1e9 / header_span if header_span > 0 else 0.0,
                        receive_rate_hz=(len(samples) - 1) * 1e9 / receive_span if receive_span > 0 else 0.0,
                        gaps_over_threshold=self._gaps, gap_threshold_ms=self.gap_threshold_ns / 1e6,
                        max_gap_ms=self._max_gap_ns / 1e6,
                        nominal_missing_estimate=self._missing,
                        nonmonotonic_timestamps=self._nonmonotonic, duplicate_timestamps=self._duplicates,
                        negative_timestamps=self._negative,
                        last_header_ns=self._last,
                        receive_age_seconds=(now_ns - self._received) * 1e-9 if self._received is not None else None,
                        loss_location="unknown_without_udp_and_driver_counters")
