import copy
import struct
import time
import unittest

from capture_health import TimeLockGate, replace_serialized_stamp, serialized_stamp


def diagnostic(mode=2, sequence=1):
    stream = dict(observed=True, age_seconds=.01, lock_duration_seconds=3.0,
                  time_type=mode, time_type_changes=0, raw_timestamp_ns=10_000_000_000,
                  host_receive_unix_ns=10_001_000_000)
    return dict(schema_version=1, driver_session='run1', sequence=sequence, published_unix_ns=time.time_ns(),
                devices=[dict(handle=1, points=copy.deepcopy(stream), imu=copy.deepcopy(stream))])


class LockTests(unittest.TestCase):
    def settled(self, mode=2):
        gate = TimeLockGate()
        for index in range(23):
            gate.observe(diagnostic(mode, index + 1), now=index * .1)
        self.assertTrue(gate.snapshot(2.2)['time_lock_verified'])
        return gate

    def test_gps_and_ptp_require_continuous_local_evidence(self):
        for mode, field in [(2, 'gps_lock_verified'), (1, 'ptp_lock_verified')]:
            gate = self.settled(mode)
            self.assertTrue(gate.snapshot(2.2)[field])
            self.assertFalse(gate.snapshot(2.8)['time_lock_verified'])

    def test_unlocked_mixed_stale_and_wrong_epoch_fail_closed(self):
        cases = [diagnostic(0), diagnostic(), diagnostic(), diagnostic(), {}]
        cases[1]['devices'][0]['imu']['time_type'] = 1
        cases[2]['devices'][0]['points']['age_seconds'] = .6
        cases[3]['devices'][0]['points']['raw_timestamp_ns'] += 1_000_000_000
        for message in cases:
            gate = self.settled()
            gate.observe(message, now=2.3)
            self.assertFalse(gate.snapshot(2.3)['time_lock_verified'])

    def test_restart_mode_transition_and_duplicate_reset_settling(self):
        for mutation in ('session', 'mode', 'counter', 'duplicate'):
            gate = self.settled()
            message = diagnostic(sequence=24)
            if mutation == 'session': message['driver_session'] = 'run2'
            if mutation == 'mode':
                for name in ('points', 'imu'): message['devices'][0][name]['time_type'] = 1
            if mutation == 'counter': message['devices'][0]['imu']['time_type_changes'] = 2
            if mutation == 'duplicate': message['sequence'] = 23
            gate.observe(message, now=2.3)
            self.assertFalse(gate.snapshot(2.3)['time_lock_verified'])

    def test_delayed_diagnostics_cannot_reestablish_lock(self):
        gate = self.settled()
        message = diagnostic(sequence=24)
        message['published_unix_ns'] -= 1_000_000_000
        gate.observe(message, now=2.3)
        self.assertFalse(gate.snapshot(2.3)['time_lock_verified'])

    def test_receive_gap_cannot_reuse_previously_settled_lock(self):
        gate = self.settled()
        gate.observe(diagnostic(sequence=24), now=3)
        self.assertFalse(gate.snapshot(3)['time_lock_verified'])


class CdrTests(unittest.TestCase):
    def test_replaces_only_header_stamp_preserving_payload_and_endianness(self):
        for marker, endian in [(b'\x00\x01\x00\x00', '<'), (b'\x00\x00\x00\x00', '>')]:
            raw = marker + struct.pack(endian + 'iI', 7, 123) + b'camera/pixels\x00\xff'
            self.assertEqual(serialized_stamp(raw), 7_000_000_123)
            updated = replace_serialized_stamp(raw, 8_999_999_999)
            self.assertEqual(serialized_stamp(updated), 8_999_999_999)
            self.assertEqual(updated[12:], raw[12:])

    def test_bad_encapsulation_is_rejected(self):
        with self.assertRaises(ValueError): serialized_stamp(b'bad')


if __name__ == '__main__': unittest.main()
