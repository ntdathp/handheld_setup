"""Fast DDS ingress separated from GUI work and bounded by retained bytes."""
import collections
import queue
import threading
import time


class IngressOverflow(RuntimeError):
    pass


class RosIngress:
    def __init__(self, max_queue_bytes=256 * 1024**2, max_queue_messages=8192):
        if max_queue_bytes <= 0 or max_queue_messages <= 0:
            raise ValueError("Ingress queue limits must be positive")
        self._max_bytes, self._max_messages = max_queue_bytes, max_queue_messages
        self._lock = threading.Lock()
        self._queue = collections.deque()
        self._bytes = self._peak_bytes = self._peak_messages = 0
        self._received = collections.Counter()
        self._rejected = collections.Counter()
        self._error = None

    def put(self, topic, payload, received_ns=None):
        payload = bytes(payload)
        with self._lock:
            # Capture the actual callback receipt inside the same critical
            # section as insertion, so a stop cutoff cannot miss a pre-cutoff
            # timestamp whose queue insertion is still waiting on this lock.
            received_ns = time.time_ns() if received_ns is None else int(received_ns)
            if self._error is not None:
                self._rejected[topic] += 1
                return False
            if (self._bytes + len(payload) > self._max_bytes or
                    len(self._queue) + 1 > self._max_messages):
                self._error = IngressOverflow(
                    f"ROS ingress queue full ({len(self._queue)} messages, {self._bytes} bytes); "
                    "stop this capture and reduce processing/disk load")
                self._rejected[topic] += 1
                return False
            self._queue.append((topic, payload, received_ns))
            self._bytes += len(payload)
            self._received[topic] += 1
            self._peak_bytes = max(self._peak_bytes, self._bytes)
            self._peak_messages = max(self._peak_messages, len(self._queue))
            return True

    def raise_if_failed(self):
        with self._lock:
            if self._error is not None:
                raise self._error

    def get_nowait(self):
        with self._lock:
            if not self._queue:
                raise queue.Empty
            item = self._queue.popleft()
            self._bytes -= len(item[1])
            return item

    def drain(self, max_messages=512):
        if max_messages <= 0:
            raise ValueError("drain limit must be positive")
        with self._lock:
            items = [self._queue.popleft() for _ in range(min(max_messages, len(self._queue)))]
            self._bytes -= sum(len(item[1]) for item in items)
            return items

    def snapshot(self):
        with self._lock:
            return dict(queue_bytes=self._bytes, queue_messages=len(self._queue),
                        queue_peak_bytes=self._peak_bytes, queue_peak_messages=self._peak_messages,
                        queue_limit_bytes=self._max_bytes, queue_limit_messages=self._max_messages,
                        accepted_messages=dict(self._received), rejected_messages=dict(self._rejected),
                        error=str(self._error) if self._error is not None else "")

    def pending_before(self, cutoff_ns):
        """Count already received messages still awaiting main-worker processing."""
        with self._lock:
            return sum(item[2] <= cutoff_ns for item in self._queue)
