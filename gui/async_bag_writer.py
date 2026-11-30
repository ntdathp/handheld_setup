"""Bounded recorder queue: disk operations have exactly one owner thread.

The receive callback never waits for disk IO. Saturation is a recording failure,
not permission to silently discard a sensor message. Accepted messages drain on
close; an IO failure marks the result partial and reports any abandoned queue.
"""
import collections
import copy
import threading
import time


class RecorderError(RuntimeError):
    pass


class RecorderBackpressure(RecorderError):
    pass


class AsyncBagWriter:
    def __init__(self, factory, max_queue_bytes=256 * 1024**2, max_queue_messages=8192):
        if max_queue_bytes <= 0 or max_queue_messages <= 0:
            raise ValueError("Recorder queue limits must be positive")
        self._factory = factory
        self._max_bytes = max_queue_bytes
        self._max_messages = max_queue_messages
        self._condition = threading.Condition()
        self._queue = collections.deque()
        self._pending_bytes = self._pending_messages = 0
        self._peak_bytes = self._peak_messages = 0
        self._counts = collections.Counter()
        self._written = collections.Counter()
        self._abandoned = collections.Counter()
        self._bytes = 0
        self._error = None
        self._close_request = None
        self._accepting = True
        self._summary = {}
        self._ready = threading.Event()
        self._done = threading.Event()
        self._thread = threading.Thread(target=self._run, name="bag-disk-writer", daemon=False)
        self._thread.start()
        self._ready.wait()
        if self._error:
            self._thread.join()
            raise RecorderError(f"Cannot open bag: {self._error}") from self._error

    @property
    def path(self):
        with self._condition:
            return self._path

    @property
    def storage(self):
        return self._storage

    @property
    def topics(self):
        return dict(self._topics)

    @property
    def started(self):
        return self._started

    @property
    def counts(self):
        with self._condition:
            return self._counts.copy()

    @property
    def bytes(self):
        with self._condition:
            return self._bytes

    @property
    def summary(self):
        """A snapshot. Use update_summary() to mutate the recorder summary."""
        with self._condition:
            return copy.deepcopy(self._summary)

    def snapshot(self):
        with self._condition:
            return self._stats_locked()

    def _stats_locked(self):
        return dict(queue_bytes=self._pending_bytes, queue_messages=self._pending_messages,
                    queue_peak_bytes=self._peak_bytes, queue_peak_messages=self._peak_messages,
                    queue_limit_bytes=self._max_bytes, queue_limit_messages=self._max_messages,
                    accepted_messages=dict(self._counts), written_messages=dict(self._written),
                    abandoned_messages=dict(self._abandoned), error=str(self._error) if self._error else "")

    def raise_if_failed(self):
        with self._condition:
            if self._error:
                raise RecorderError(f"Recorder failed: {self._error}") from self._error

    def _check_accepting_locked(self):
        if self._error:
            raise RecorderError(f"Recorder failed: {self._error}") from self._error
        if not self._accepting:
            raise RecorderError("The recorder is closing or closed")

    def _reserve_locked(self, size):
        self._check_accepting_locked()
        # Include the in-flight write: those bytes remain retained during IO.
        if (self._pending_bytes + size > self._max_bytes or
                self._pending_messages + 1 > self._max_messages):
            error = RecorderBackpressure(
                f"Recorder queue full ({self._pending_messages} messages, "
                f"{self._pending_bytes} bytes); refusing to drop data silently")
            self._error = error
            self._accepting = False
            raise error
        self._pending_bytes += size
        self._pending_messages += 1
        self._peak_bytes = max(self._peak_bytes, self._pending_bytes)
        self._peak_messages = max(self._peak_messages, self._pending_messages)

    def write(self, topic, payload, timestamp=None):
        # An immutable bytes object is retained without another full-image copy.
        payload = bytes(payload)
        timestamp = time.time_ns() if timestamp is None else int(timestamp)
        with self._condition:
            self._reserve_locked(len(payload))
            self._queue.append(("write", topic, payload, timestamp))
            self._counts[topic] += 1
            self._bytes += len(payload)
            self._condition.notify()

    def update_summary(self, fields=None, **values):
        values = copy.deepcopy(dict(fields or {}, **values))
        with self._condition:
            self._reserve_locked(0)
            self._queue.append(("summary", values))
            self._summary.update(values)
            self._condition.notify()

    def close(self, reason="user_stop", complete=True):
        with self._condition:
            if self._close_request is None:
                self._accepting = False
                self._close_request = (reason, complete)
                self._condition.notify()
        self._done.wait()
        self._thread.join()
        with self._condition:
            if self._close_error:
                raise RecorderError(f"Bag finalization failed: {self._close_error}") from self._close_error
            return copy.deepcopy(self._summary)

    def _run(self):
        session = None
        self._close_error = None
        try:
            session = self._factory()
            with self._condition:
                self._path, self._storage = session.path, session.storage
                self._topics, self._started = dict(session.topics), session.started
                self._summary = copy.deepcopy(session.summary)
            self._ready.set()
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._queue or self._close_request is not None)
                    if not self._queue:
                        break
                    item = self._queue.popleft()
                try:
                    if item[0] == "write":
                        session.write(*item[1:])
                        with self._condition:
                            self._written[item[1]] += 1
                    else:
                        session.summary.update(item[1])
                except Exception as error:
                    with self._condition:
                        if self._error is None:
                            self._error = error
                        self._accepting = False
                        # A failed IO cannot be retried safely: a partial write may
                        # already have reached disk. Account for all remaining data.
                        if item[0] == "write":
                            self._abandoned[item[1]] += 1
                        for pending in self._queue:
                            if pending[0] == "write":
                                self._abandoned[pending[1]] += 1
                        self._queue.clear()
                        self._pending_bytes = self._pending_messages = 0
                    # Wait for the owner to observe the failure and request close.
                    with self._condition:
                        self._condition.wait_for(lambda: self._close_request is not None)
                    break
                else:
                    with self._condition:
                        self._pending_messages -= 1
                        if item[0] == "write":
                            self._pending_bytes -= len(item[2])
            with self._condition:
                reason, complete = self._close_request
                if self._error:
                    reason = f"{reason}; recorder_failure: {self._error}"
                    complete = False
                session.summary["recorder"] = self._stats_locked()
            summary = session.close(reason, complete)
            with self._condition:
                self._path = session.path
                self._summary = copy.deepcopy(summary)
        except Exception as error:
            with self._condition:
                if self._error is None:
                    self._error = error
                self._accepting = False
                self._close_error = error
                if session is not None:
                    self._path = session.path
                    self._summary = copy.deepcopy(session.summary)
        finally:
            self._ready.set()
            self._done.set()
