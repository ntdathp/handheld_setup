"""Associate FLIR hardware timestamps with ESP32 trigger edges, never arrivals.

The first association is bounded by a GenICam TimestampLatch exchange captured
before ARM. Host arrival time alone is deliberately insufficient: USB can delay
a frame by more than one trigger period. After anchoring, nearby camera hardware
timestamps constrain every association, including skipped frames. The stamp is
the trigger edge plus actual TriggerDelay and optionally half the exposure.

Blackfly S chunk timestamps represent exposure end; callers may explicitly set
``timestamp_reference='start'`` for a camera with different documented semantics.
"""
from collections import OrderedDict
from dataclasses import dataclass
import math
import time


class TimestampMappingError(RuntimeError):
    pass


def _field(message, name):
    return message[name] if isinstance(message, dict) else getattr(message, name)


def _header_ns(message):
    if isinstance(message, dict):
        return int(message['header_ns'])
    return int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)


@dataclass(frozen=True)
class Trigger:
    session: int
    index: int
    stamp_ns: int
    uncertainty_ns: int


class TriggerTimestampMapper:
    def __init__(self, timestamp_reference='end', midpoint=True,
                 pending_timeout_ns=1_000_000_000, period_ns=100_000_000,
                 max_clock_drift_ppm=200, history=256):
        if timestamp_reference not in ('start', 'end'):
            raise ValueError('camera timestamp reference must be start or end')
        self.timestamp_reference = timestamp_reference
        self.midpoint = bool(midpoint)
        self.pending_timeout_ns = int(pending_timeout_ns)
        self.period_ns = int(period_ns)
        self.max_clock_drift_ppm = float(max_clock_drift_ppm)
        self.history = int(history)
        if min(self.pending_timeout_ns, self.period_ns, self.history) <= 0:
            raise ValueError('mapping limits must be positive')
        self.reset()

    def reset(self):
        self.triggers = {}
        self.pending = OrderedDict()
        self.mappings = OrderedDict()
        self.acquisition_id = self.session = None
        self.error = ''
        self.mapped_frames = 0
        self.last_mapping = None
        self.last_received_ns = None

    def _fail(self, text):
        self.error = text
        raise TimestampMappingError(text)

    def _check_error(self):
        if self.error:
            raise TimestampMappingError(self.error)

    def add_trigger(self, session, index, stamp_ns, received_ns=None, uncertainty_ns=0):
        self._check_error()
        trigger = Trigger(int(session), int(index), int(stamp_ns), int(uncertainty_ns))
        if min(trigger.session, trigger.index, trigger.stamp_ns, trigger.uncertainty_ns) < 0:
            self._fail('Invalid ESP32 trigger identity/time')
        if trigger.uncertainty_ns >= self.period_ns // 4:
            self._fail('ESP32 epoch uncertainty is too large to identify a camera trigger')
        if self.session is not None and trigger.session != self.session:
            self._fail('ESP32 session changed; restart sensors before remapping camera timestamps')
        self.session = trigger.session
        old = self.triggers.get(trigger.index)
        if old is not None and old != trigger:
            self._fail('Conflicting duplicate ESP32 trigger')
        for other in self.triggers.values():
            if (trigger.index - other.index) * (trigger.stamp_ns - other.stamp_ns) <= 0 and other.index != trigger.index:
                self._fail('ESP32 trigger clock/counter moved backward')
        self.triggers[trigger.index] = trigger
        self._resolve()
        while len(self.triggers) > self.history:
            del self.triggers[min(self.triggers)]

    def add_metadata(self, message, received_ns=None):
        self._check_error()
        now = time.time_ns() if received_ns is None else int(received_ns)
        try:
            frame = dict(header_ns=_header_ns(message), camera_time=int(_field(message, 'camera_time')),
                         exposure_time=float(_field(message, 'exposure_time')),
                         camera_frame_id=int(_field(message, 'camera_frame_id')),
                         acquisition_id=int(_field(message, 'acquisition_id')),
                         camera_latch_ns=int(_field(message, 'camera_latch_ns')),
                         host_latch_before_ns=int(_field(message, 'host_latch_before_ns')),
                         host_latch_after_ns=int(_field(message, 'host_latch_after_ns')),
                         trigger_delay_us=float(_field(message, 'trigger_delay_us')))
        except (KeyError, AttributeError, TypeError, ValueError) as exc:
            self._fail(f'Camera metadata lacks hardware clock reference; rebuild bundled FLIR driver: {exc}')
        if (min(frame[k] for k in ('header_ns', 'camera_time', 'acquisition_id',
                                  'host_latch_before_ns', 'host_latch_after_ns')) <= 0 or
                frame['camera_frame_id'] < 0 or frame['camera_latch_ns'] < 0 or
                frame['host_latch_after_ns'] < frame['host_latch_before_ns'] or
                not math.isfinite(frame['exposure_time']) or not 0 < frame['exposure_time'] < 100_000 or
                not math.isfinite(frame['trigger_delay_us']) or not 0 <= frame['trigger_delay_us'] < 100_000):
            self._fail('Invalid camera clock latch/exposure/TriggerDelay readback')
        if self.acquisition_id is not None and frame['acquisition_id'] != self.acquisition_id:
            self._fail('Camera acquisition restarted; restart sensors before recording')
        self.acquisition_id = frame['acquisition_id']
        header = frame['header_ns']
        if header in self.mappings:
            old = self.mappings[header]
            keys = ('camera_time', 'camera_frame_id', 'acquisition_id', 'trigger_delay_us',
                    'camera_latch_ns', 'host_latch_before_ns', 'host_latch_after_ns')
            if any(old[k] != frame[k] for k in keys) or old['exposure_us'] != frame['exposure_time']:
                self._fail('Conflicting camera metadata for the same original header')
            return dict(old)
        if header in self.pending and self.pending[header][0] != frame:
            self._fail('Conflicting duplicate camera metadata')
        self.pending.setdefault(header, (frame, now))
        if len(self.pending) > self.history:
            self._fail('Camera metadata mapping queue overflow')
        self._resolve()
        return self.lookup(header)

    def _camera_trigger_time(self, frame):
        # Remove exposure end and the actual configured trigger delay to compare
        # clocks at the same physical event; output stamp uses the ESP32 edge.
        exposure_ns = round(frame['exposure_time'] * 1000) if self.timestamp_reference == 'end' else 0
        return frame['camera_time'] - exposure_ns - round(frame['trigger_delay_us'] * 1000)

    def _bounds(self, frame):
        camera_ns = self._camera_trigger_time(frame)
        if self.mappings:
            anchor = min(self.mappings.values(), key=lambda m: abs(m['camera_trigger_time_ns'] - camera_ns))
            delta = camera_ns - anchor['camera_trigger_time_ns']
            tolerance = 2_000_000 + math.ceil(abs(delta) * self.max_clock_drift_ppm / 1e6)
            if tolerance >= self.period_ns // 4:
                self._fail('Camera hardware clock anchor is too old; restart sensors')
            return anchor['trigger_ns'] + delta - tolerance, anchor['trigger_ns'] + delta + tolerance
        delta = camera_ns - frame['camera_latch_ns']
        tolerance = 1_000_000 + math.ceil(abs(delta) * self.max_clock_drift_ppm / 1e6)
        low = frame['host_latch_before_ns'] + delta - tolerance
        high = frame['host_latch_after_ns'] + delta + tolerance
        end_offset = round(frame['trigger_delay_us'] * 1000)
        if self.timestamp_reference == 'end':
            end_offset += round(frame['exposure_time'] * 1000)
        if frame['header_ns'] + 2_000_000 < low + end_offset:
            self._fail('Camera latch predicts capture after host reception; check host clock step/reference')
        # With a wide latch, even the absence of a currently queued neighboring
        # trigger cannot be treated as evidence of a unique association.
        uncertainty = max((t.uncertainty_ns for t in self.triggers.values()), default=0)
        if high - low + 2 * uncertainty >= self.period_ns // 2:
            self._fail('Camera TimestampLatch interval is too wide; trigger association is ambiguous')
        return low, high

    def _resolve(self):
        if not self.triggers:
            return
        # Sort by hardware time, so metadata delivered out of order cannot shift
        # the trigger index of every following frame.
        for header, (frame, received_ns) in sorted(list(self.pending.items()), key=lambda item: item[1][0]['camera_time']):
            low, high = self._bounds(frame)
            candidates = [t for t in self.triggers.values()
                          if low - t.uncertainty_ns <= t.stamp_ns <= high + t.uncertainty_ns]
            if len(candidates) > 1:
                self._fail('Camera hardware timestamp matches multiple trigger edges')
            if not candidates:
                if max(t.stamp_ns - t.uncertainty_ns for t in self.triggers.values()) > high + self.period_ns:
                    self._fail('Camera frame has no corresponding ESP32 hardware trigger')
                continue
            trigger = candidates[0]
            camera_ns = self._camera_trigger_time(frame)
            for previous in self.mappings.values():
                time_delta = camera_ns - previous['camera_trigger_time_ns']
                frame_delta = frame['camera_frame_id'] - previous['camera_frame_id']
                trigger_delta = trigger.index - previous['trigger_index']
                if time_delta == 0 or frame_delta == 0 or trigger_delta == 0:
                    self._fail('Duplicate/reset camera frame or trigger identity')
                if time_delta * frame_delta <= 0 or time_delta * trigger_delta <= 0:
                    self._fail('Camera hardware clock/frame counter moved backward')
            stamp_ns = trigger.stamp_ns + round(frame['trigger_delay_us'] * 1000)
            if self.midpoint:
                stamp_ns += round(frame['exposure_time'] * 500)
            mapping = dict(original_header_ns=header, stamp_ns=stamp_ns,
                           session=trigger.session, trigger_index=trigger.index,
                           trigger_ns=trigger.stamp_ns, camera_time=frame['camera_time'],
                           camera_trigger_time_ns=camera_ns,
                           camera_frame_id=frame['camera_frame_id'], acquisition_id=frame['acquisition_id'],
                           exposure_us=frame['exposure_time'], trigger_delay_us=frame['trigger_delay_us'],
                           timestamp_reference=self.timestamp_reference, midpoint=self.midpoint,
                           camera_latch_ns=frame['camera_latch_ns'],
                           host_latch_before_ns=frame['host_latch_before_ns'],
                           host_latch_after_ns=frame['host_latch_after_ns'],
                           association_method='bounded_latch_then_camera_hardware_clock')
            self.mappings[header] = mapping
            del self.pending[header]
            self.mapped_frames += 1
            if self.last_received_ns is None or received_ns >= self.last_received_ns:
                self.last_mapping = mapping
                self.last_received_ns = received_ns
            while len(self.mappings) > self.history:
                self.mappings.popitem(last=False)

    def lookup(self, original_header_ns):
        self._check_error()
        mapping = self.mappings.get(int(original_header_ns))
        return dict(mapping) if mapping is not None else None

    def snapshot(self, now_ns=None):
        now_ns = time.time_ns() if now_ns is None else int(now_ns)
        if not self.error and any(now_ns - received > self.pending_timeout_ns for _, received in self.pending.values()):
            self.error = 'Camera frame did not acquire an unambiguous trigger within the mapping timeout'
        age_ns = None if self.last_received_ns is None else now_ns - self.last_received_ns
        healthy = (not self.error and self.mapped_frames >= 2 and age_ns is not None
                   and 0 <= age_ns <= self.pending_timeout_ns)
        return dict(healthy=healthy, ready=healthy, error=self.error,
                    mapped_frames=self.mapped_frames, pending_metadata=len(self.pending),
                    last_mapping=dict(self.last_mapping) if self.last_mapping else None,
                    age_ns=age_ns, session=self.session, acquisition_id=self.acquisition_id,
                    timestamp_reference=self.timestamp_reference, midpoint=self.midpoint)
