"""Verify raw Livox clock evidence; a live Unix ROS header is insufficient."""
import math
import time


class TimeLockGate:
    def __init__(self, settle_seconds=2.0, stale_seconds=0.5, epoch_tolerance_ns=100_000_000):
        self.settle_seconds = settle_seconds
        self.stale_seconds = stale_seconds
        self.epoch_tolerance_ns = epoch_tolerance_ns
        self.reset()

    def reset(self):
        self.last_received = None
        self.stable_since = None
        self.identity = None
        self.sequence = None
        self.evidence = None
        self.reason = 'Waiting for raw Livox GPS/PTP diagnostics'

    def observe(self, message, now=None, unix_ns=None):
        now = time.monotonic() if now is None else now
        unix_ns = time.time_ns() if unix_ns is None else unix_ns
        try:
            if message['schema_version'] != 1:
                raise ValueError('Unsupported Livox diagnostic schema; rebuild the bundled driver')
            transport_age = (unix_ns - int(message['published_unix_ns'])) * 1e-9
            if not -.1 <= transport_age <= self.stale_seconds:
                raise ValueError('Delayed Livox diagnostics cannot verify current GPS/PTP lock')
            transport_age = max(0.0, transport_age)
            session, sequence = str(message['driver_session']), int(message['sequence'])
            if not session:
                raise ValueError('Missing Livox driver session')
            if self.evidence and session == self.evidence['driver_session'] and sequence <= self.sequence:
                raise ValueError('Duplicate or reordered Livox diagnostics')
            devices = message['devices']
            if len(devices) != 1:
                raise ValueError('This rig requires exactly one Livox device')
            device = devices[0]
            types, transitions = [], []
            for name in ('points', 'imu'):
                stream = device[name]
                age = float(stream['age_seconds'])
                duration = float(stream['lock_duration_seconds'])
                if not stream['observed'] or not math.isfinite(age) or not 0 <= age + transport_age <= self.stale_seconds:
                    raise ValueError(f'Livox {name} raw packets are stale')
                mode = int(stream['time_type'])
                if mode not in (1, 2):
                    raise ValueError(f'Livox {name} is not GPS/PTP locked (time_type={mode})')
                if not math.isfinite(duration) or duration < self.settle_seconds:
                    raise ValueError(f'Waiting for stable Livox {name} GPS/PTP lock')
                if abs(int(stream['raw_timestamp_ns']) - int(stream['host_receive_unix_ns'])) > self.epoch_tolerance_ns:
                    raise ValueError(f'Livox {name} epoch differs from host/ESP32 epoch by over 100 ms')
                types.append(mode)
                transitions.append(int(stream['time_type_changes']))
            if types[0] != types[1]:
                raise ValueError('Livox point and IMU clocks use different sync sources')
            identity = (session, str(device['handle']), types[0], *transitions)
            if identity != self.identity or self.last_received is None or now - self.last_received > self.stale_seconds:
                self.stable_since = now
            self.identity = identity
            self.sequence = sequence
            self.last_received = now
            self.evidence = message
            self.reason = ''
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            self.stable_since = None
            self.identity = None
            self.reason = str(error)

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        age = None if self.last_received is None else now - self.last_received
        fresh = age is not None and 0 <= age <= self.stale_seconds
        stable = self.stable_since is not None and now - self.stable_since >= self.settle_seconds
        verified = bool(fresh and stable and self.identity and not self.reason)
        mode = self.identity[2] if self.identity else None
        reason = self.reason
        if not reason and not fresh:
            reason = 'Livox raw clock diagnostics stopped'
        elif not reason and not stable:
            reason = 'Waiting for two seconds of continuous GPS/PTP evidence'
        return dict(time_lock_verified=verified, gps_lock_verified=verified and mode == 2,
                    ptp_lock_verified=verified and mode == 1, time_type=mode,
                    source={1: 'PTP', 2: 'GPS'}.get(mode, 'unverified'), age_seconds=age,
                    reason=reason, evidence=self.evidence)


def serialized_stamp(payload):
    """Read a standard ROS2 CDR message's leading Header without decoding pixels."""
    import struct
    if len(payload) < 12 or payload[:2] not in (b'\x00\x01', b'\x00\x00'):
        raise ValueError('Unsupported CDR encapsulation for a stamped sensor message')
    endian = '<' if payload[1] == 1 else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', payload, 4)
    if nsec >= 1_000_000_000:
        raise ValueError('Invalid serialized ROS timestamp')
    return sec * 1_000_000_000 + nsec


def replace_serialized_stamp(payload, stamp_ns):
    import struct
    serialized_stamp(payload)
    sec, nsec = divmod(stamp_ns, 1_000_000_000)
    endian = '<' if payload[1] == 1 else '>'
    return payload[:4] + struct.pack(endian + 'iI', sec, nsec) + payload[12:]
