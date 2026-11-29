"""Regression cases for camera timing: no hardware or ROS installation needed."""
import unittest

from trigger_timestamp import TimestampMappingError, TriggerTimestampMapper


EPOCH = 1_795_875_074_000_000_000
CAMERA = 120_000_000_000
PERIOD = 100_000_000


def frame(index, exposure=9993, delay=40, **updates):
    # Hardware timestamp is exposure END; arrival may have arbitrary delay.
    result = dict(header_ns=EPOCH + index * PERIOD + 52_000_000,
                  camera_time=CAMERA + index * PERIOD + round((exposure + delay) * 1000),
                  exposure_time=exposure, trigger_delay_us=delay, camera_frame_id=index + 1,
                  acquisition_id=7, camera_latch_ns=CAMERA - 2_000_000_000,
                  host_latch_before_ns=EPOCH - 2_001_000_000,
                  host_latch_after_ns=EPOCH - 1_999_000_000)
    result.update(updates)
    return result


def add_trigger(mapper, index, **kwargs):
    mapper.add_trigger(123, index, EPOCH + index * PERIOD, uncertainty_ns=3_000_000, **kwargs)


class CameraTriggerTimestampTests(unittest.TestCase):
    def test_exposure_midpoint_from_trigger_and_delay(self):
        mapper = TriggerTimestampMapper()
        add_trigger(mapper, 0)
        mapped = mapper.add_metadata(frame(0), received_ns=EPOCH + 60_000_000)
        self.assertEqual(mapped['stamp_ns'], EPOCH + 40_000 + 4_996_500)
        self.assertEqual(mapped['timestamp_reference'], 'end')
        self.assertEqual(mapped['original_header_ns'], EPOCH + 52_000_000)
        self.assertEqual(mapper.lookup(mapped['original_header_ns']), mapped)

    def test_first_received_frame_is_not_assumed_to_be_first_trigger(self):
        mapper = TriggerTimestampMapper()
        for index in range(4):
            add_trigger(mapper, index)
        # Lost initial camera messages and arbitrary USB delay do not slide indices.
        mapped = mapper.add_metadata(frame(2, header_ns=EPOCH + 900_000_000), received_ns=EPOCH + 900_000_000)
        self.assertEqual(mapped['trigger_index'], 2)

    def test_metadata_can_precede_trigger(self):
        mapper = TriggerTimestampMapper()
        source = frame(0)
        self.assertIsNone(mapper.add_metadata(source, received_ns=EPOCH + 50_000_000))
        add_trigger(mapper, 0)
        self.assertEqual(mapper.lookup(source['header_ns'])['trigger_index'], 0)

    def test_missing_frame_does_not_shift_later_frames(self):
        mapper = TriggerTimestampMapper()
        for index in range(6):
            add_trigger(mapper, index)
        for index in (0, 1, 4, 5):
            mapped = mapper.add_metadata(frame(index), received_ns=EPOCH + index * PERIOD + 60_000_000)
            self.assertEqual(mapped['trigger_index'], index)

    def test_metadata_and_trigger_reordering(self):
        mapper = TriggerTimestampMapper()
        for index in (2, 0, 3, 1):
            add_trigger(mapper, index)
        for index in (2, 0, 3, 1):
            mapped = mapper.add_metadata(frame(index), received_ns=EPOCH + 500_000_000)
            self.assertEqual(mapped['trigger_index'], index)

    def test_exposure_update_removes_end_timestamp_shift(self):
        mapper = TriggerTimestampMapper()
        for index in range(3):
            add_trigger(mapper, index)
        first = mapper.add_metadata(frame(0, exposure=10_000))
        second = mapper.add_metadata(frame(1, exposure=20_000))
        self.assertEqual(second['trigger_index'], 1)
        self.assertEqual(second['stamp_ns'] - first['stamp_ns'], PERIOD + 5_000_000)

    def test_start_reference_and_exposure_start_output(self):
        mapper = TriggerTimestampMapper(timestamp_reference='start', midpoint=False)
        add_trigger(mapper, 0)
        mapped = mapper.add_metadata(frame(0, camera_time=CAMERA + 40_000))
        self.assertEqual(mapped['stamp_ns'], EPOCH + 40_000)

    def test_hardware_clock_drift_tracks_without_arrival_clock(self):
        mapper = TriggerTimestampMapper()
        for index in range(100):
            add_trigger(mapper, index)
            source = frame(index)
            source['camera_time'] += index * 10_000  # 100 ppm device drift
            mapped = mapper.add_metadata(source, received_ns=EPOCH + index * PERIOD + 60_000_000)
            self.assertEqual(mapped['trigger_index'], index)
        self.assertTrue(mapper.snapshot(EPOCH + 10_000_000_000)['healthy'])

    def test_wide_latch_interval_is_ambiguous_even_with_one_trigger(self):
        mapper = TriggerTimestampMapper()
        add_trigger(mapper, 0)
        with self.assertRaisesRegex(TimestampMappingError, 'too wide'):
            mapper.add_metadata(frame(0, host_latch_before_ns=EPOCH - 2_060_000_000,
                                      host_latch_after_ns=EPOCH - 1_940_000_000))
        self.assertFalse(mapper.snapshot(EPOCH)['healthy'])

    def test_unknown_driver_metadata_cannot_use_arrival_time(self):
        mapper = TriggerTimestampMapper()
        source = frame(0)
        del source['camera_latch_ns']
        with self.assertRaisesRegex(TimestampMappingError, 'rebuild bundled FLIR'):
            mapper.add_metadata(source)

    def test_zero_latch_reference_fails_closed(self):
        mapper = TriggerTimestampMapper()
        with self.assertRaisesRegex(TimestampMappingError, 'Invalid camera clock latch'):
            mapper.add_metadata(frame(0, host_latch_before_ns=0, host_latch_after_ns=0))

    def test_host_clock_step_between_latch_and_arm_is_not_cycle_shift(self):
        mapper = TriggerTimestampMapper()
        for index in range(3):
            add_trigger(mapper, index)
        with self.assertRaisesRegex(TimestampMappingError, 'capture after host reception'):
            mapper.add_metadata(frame(1, header_ns=EPOCH + 52_000_000))

    def test_acquisition_restart_requires_explicit_reset(self):
        mapper = TriggerTimestampMapper()
        add_trigger(mapper, 0)
        mapper.add_metadata(frame(0))
        with self.assertRaisesRegex(TimestampMappingError, 'acquisition restarted'):
            mapper.add_metadata(frame(1, acquisition_id=8))
        mapper.reset()
        add_trigger(mapper, 1)
        self.assertEqual(mapper.add_metadata(frame(1, acquisition_id=8))['trigger_index'], 1)

    def test_frame_counter_reset_fails_closed(self):
        mapper = TriggerTimestampMapper()
        add_trigger(mapper, 0)
        add_trigger(mapper, 1)
        mapper.add_metadata(frame(0, camera_frame_id=20))
        with self.assertRaisesRegex(TimestampMappingError, 'counter moved backward'):
            mapper.add_metadata(frame(1, camera_frame_id=1))

    def test_conflicting_duplicates_are_rejected(self):
        mapper = TriggerTimestampMapper()
        add_trigger(mapper, 0)
        mapper.add_metadata(frame(0))
        self.assertEqual(mapper.add_metadata(frame(0))['trigger_index'], 0)
        with self.assertRaisesRegex(TimestampMappingError, 'Conflicting camera metadata'):
            mapper.add_metadata(frame(0, exposure_time=20_000))

    def test_missing_trigger_times_out_without_guessing(self):
        mapper = TriggerTimestampMapper()
        add_trigger(mapper, 0)
        self.assertIsNone(mapper.add_metadata(frame(1), received_ns=EPOCH + 150_000_000))
        status = mapper.snapshot(EPOCH + 1_200_000_000)
        self.assertFalse(status['healthy'])
        self.assertIn('timeout', status['error'])

    def test_esp_session_change_and_uncertain_epoch_are_rejected(self):
        mapper = TriggerTimestampMapper()
        add_trigger(mapper, 0)
        with self.assertRaisesRegex(TimestampMappingError, 'session changed'):
            mapper.add_trigger(456, 1, EPOCH + PERIOD)
        mapper = TriggerTimestampMapper()
        with self.assertRaisesRegex(TimestampMappingError, 'uncertainty is too large'):
            mapper.add_trigger(123, 0, EPOCH, uncertainty_ns=25_000_000)

    def test_ready_requires_fresh_multiple_mappings(self):
        mapper = TriggerTimestampMapper()
        for index in range(2):
            add_trigger(mapper, index)
            mapper.add_metadata(frame(index), received_ns=EPOCH + index * PERIOD + 60_000_000)
        self.assertTrue(mapper.snapshot(EPOCH + 200_000_000)['ready'])
        self.assertFalse(mapper.snapshot(EPOCH + 2_000_000_000)['ready'])


if __name__ == '__main__':
    unittest.main()
