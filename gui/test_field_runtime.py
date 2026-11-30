"""Offline regressions for F7 tuning across daylight and low-light scenes."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


RUNTIME_PATH = Path(__file__).resolve().parents[1] / "gui_update" / "field_runtime.py"
SPEC = importlib.util.spec_from_file_location("mid360s_field_runtime_under_test", RUNTIME_PATH)
runtime = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = runtime
SPEC.loader.exec_module(runtime)


def sensitivity(settings):
    exposure_us, gain_db = settings
    return exposure_us * 10 ** (gain_db / 20)


def converge(scene_light, initial=(2000.0, 0.0)):
    """Model image brightness relative to a 2 ms, zero-gain reference frame."""
    settings = initial
    for _ in range(60):
        raw_light = scene_light * sensitivity(settings) / 2000
        light = min(255.0, raw_light)
        clipped = .5 if raw_light >= 255 else 0.0
        proposed = runtime.tune_exposure(*settings, light, clipped)
        if proposed is None or proposed == settings:
            return settings, light, proposed is None
        if not (100 <= proposed[0] <= 10000 and 0 <= proposed[1] <= 30):
            raise AssertionError(f"Tuning exceeded the 10 Hz capture limits: {proposed}")
        settings = proposed
    raise AssertionError("Exposure/gain did not settle after 60 measurements")


class LowLightExposureTests(unittest.TestCase):
    def test_dim_scene_converges_using_gain_above_old_12_db_limit(self):
        settings, brightness, target_met = converge(2.0)
        self.assertTrue(target_met, (settings, brightness))
        self.assertGreater(settings[1], 12.0)
        self.assertLessEqual(settings[0], 10000.0)
        self.assertTrue(90 <= brightness <= 140)

    def test_returning_to_daylight_reduces_sensitivity_and_settles(self):
        dark_settings, _, _ = converge(2.0)
        daylight_settings, brightness, target_met = converge(112.0, dark_settings)
        self.assertTrue(target_met, (daylight_settings, brightness))
        self.assertLess(sensitivity(daylight_settings), sensitivity(dark_settings) / 20)
        self.assertEqual(daylight_settings[1], 0.0)
        self.assertTrue(90 <= brightness <= 140)

    def test_scene_beyond_available_light_stops_at_exposure_and_gain_limits(self):
        settings, brightness, target_met = converge(.01)
        self.assertFalse(target_met)
        self.assertEqual(settings, (10000.0, 30.0))
        self.assertLess(brightness, 90)
        self.assertEqual(runtime.tune_exposure(*settings, brightness, 0), settings)

    def test_highlight_clipping_reduces_sensitivity_even_with_target_mean(self):
        current = (10000.0, 20.0)
        proposed = runtime.tune_exposure(*current, 112.0, .2)
        self.assertIsNotNone(proposed)
        self.assertLess(sensitivity(proposed), sensitivity(current))

    def test_correct_exposure_is_held_without_another_adjustment(self):
        self.assertIsNone(runtime.tune_exposure(10000.0, 25.0, 112.0, 0))

    def test_invalid_frame_statistics_and_settings_are_rejected(self):
        valid = [2000.0, 0.0, 112.0, 0.0]
        for index in range(4):
            for value in (math.nan, math.inf, -math.inf):
                values = valid.copy()
                values[index] = value
                with self.subTest(index=index, value=value), self.assertRaises(ValueError):
                    runtime.tune_exposure(*values)
        for values in ((0, 0, 112, 0), (-1, 0, 112, 0), (2000, -1, 112, 0),
                       (2000, 0, -1, 0), (2000, 0, 112, -.01), (2000, 0, 112, 1.01)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                runtime.tune_exposure(*values)


class RecordingExposureLockTests(unittest.TestCase):
    def test_recorded_frames_do_not_trigger_tuning_or_change_settings(self):
        receive = Mock(return_value="recorded")
        engine = SimpleNamespace(
            writer=object(),
            config=SimpleNamespace(exposure_us=10000.0, gain_db=25.0),
            _receive=receive,
            _start_recording=Mock(),
            _poll_camera_update=Mock(),
            _stop_recording=Mock(),
            demo=True,
        )
        state = runtime.FieldState()
        monitor = runtime.FieldEngineMonitor(engine, state)
        payload = object()
        with patch.object(runtime, "frame_light") as meter, patch.object(
            monitor, "request_adjustment"
        ) as request:
            result = engine._receive("/camera/image_raw", payload)
        self.assertEqual(result, "recorded")
        receive.assert_called_once_with("/camera/image_raw", payload)
        meter.assert_not_called()
        request.assert_not_called()
        self.assertEqual((engine.config.exposure_us, engine.config.gain_db), (10000.0, 25.0))


class ReceiverOwnershipTests(unittest.TestCase):
    def test_tuning_wait_drains_ingress_without_spinning_receiver_executor(self):
        engine = SimpleNamespace(writer=None, _receive=Mock(), _start_recording=Mock(),
                                 _poll_camera_update=Mock(), _stop_recording=Mock(),
                                 executor=Mock(), ros_thread=object(), log=Mock())
        monitor = runtime.FieldEngineMonitor(engine, runtime.FieldState())
        monitor.check_session = Mock()
        monitor.finish_adjustment = Mock()
        monitor.settle_frames = 1
        engine._drain_ingress = Mock(side_effect=lambda: setattr(monitor, "settle_frames", 0))
        engine._start_recording("output")
        engine._drain_ingress.assert_called_once()
        engine.executor.spin_once.assert_not_called()
        monitor.start.assert_called_once_with("output")


if __name__ == "__main__":
    unittest.main()
