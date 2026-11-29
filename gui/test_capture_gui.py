"""Offline tests for the touchscreen UI and actual synthetic ROS bag recording."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import dataclasses
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import yaml
from PyQt5 import QtWidgets
from rclpy.serialization import serialize_message

from capture_gui import CaptureWindow, STYLE
from bag_files import delete_confirmed_bag, find_latest_bag
from sensor_capture_core import (BagSession, CaptureConfig, CaptureEngine, DemoSource,
                                 RATE_TOPICS, ReceiveRates, TOPICS)


def make_workspace(root):
    path = root / "src/livox_pointcloud_bridge/config/flir_raw_fisheye.yaml"
    path.parent.mkdir(parents=True)
    intrinsic = dict(image_width=2448, image_height=2048, distortion_model="equidistant",
                     camera_matrix=dict(data=[517.58, 0., 1272.14, 0., 517.55, 1033.11, 0., 0., 1.]),
                     distortion_coefficients=dict(data=[.0094, .0214, -.0244, .0075]))
    path.write_text(yaml.safe_dump(intrinsic))
    return intrinsic


class RateTests(unittest.TestCase):
    def test_rates_use_arrival_intervals_and_expire_when_stale(self):
        rates = ReceiveRates()
        for topic, period in zip(RATE_TOPICS, (.1, .1, .005)):
            for i in range(101):
                rates.observe(topic, 10 + i * period)
            self.assertAlmostEqual(rates.snapshot(10 + 100 * period)[topic]["hz"], 1 / period)
            self.assertEqual(rates.snapshot(13 + 100 * period)[topic]["hz"], 0)

    def test_single_message_is_not_a_frequency(self):
        rates = ReceiveRates()
        rates.observe("/livox/imu", 3)
        snapshot = rates.snapshot(3.1)["/livox/imu"]
        self.assertTrue(snapshot["fresh"])
        self.assertEqual(snapshot["hz"], 0)

    def test_window_drops_old_intervals_and_retains_total_counts(self):
        rates = ReceiveRates()
        for i in range(1001):
            rates.observe("/livox/imu", i * .005)
        current = rates.snapshot(5)["/livox/imu"]
        self.assertAlmostEqual(current["hz"], 200)
        self.assertEqual(current["count"], 1001)
        self.assertFalse(rates.snapshot(8)["/camera/image_raw"]["fresh"])


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.intrinsic = make_workspace(self.root)

    def tearDown(self):
        self.temp.cleanup()

    def record_all_once(self, writer):
        source = DemoSource(self.intrinsic)
        for topic, msg in source.messages.items():
            writer.write(topic, serialize_message(msg))

    def test_actual_mcap_contains_all_four_topics_and_finalized_metadata(self):
        writer = BagSession(self.root / "bags", demo=True)
        self.record_all_once(writer)
        summary = writer.close()
        self.assertTrue(summary["complete"])
        self.assertTrue(summary["simulated"])
        self.assertFalse(summary["hardware_synchronized"])
        self.assertEqual(summary["messages"], dict.fromkeys(TOPICS, 1))
        self.assertTrue((writer.path / "metadata.yaml").is_file())
        self.assertRegex(writer.path.name, r"^demo_\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d__\d+\.\ds")
        self.assertTrue(list(writer.path.glob(writer.path.name + "_0.mcap")))
        reader = writer.api.SequentialReader()
        reader.open(writer.api.StorageOptions(uri=str(writer.path), storage_id=writer.storage),
                    writer.api.ConverterOptions("cdr", "cdr"))
        replayed = []
        while reader.has_next():
            replayed.append(reader.read_next()[0])
        self.assertEqual(set(replayed), set(TOPICS))
        self.assertEqual(json.loads((writer.path / "capture_summary.json").read_text()), summary)
        self.assertIs(writer.close(), summary)
        with self.assertRaises(RuntimeError):
            writer.write("/livox/imu", b"late")

    def test_sqlite_fallback_is_a_valid_ros_bag(self):
        with patch("rosbag2_py.get_registered_writers", return_value={"sqlite3"}):
            writer = BagSession(self.root / "sqlite", demo=True)
        self.record_all_once(writer)
        self.assertTrue(writer.close()["complete"])
        self.assertEqual(writer.storage, "sqlite3")
        self.assertTrue(list(writer.path.glob("*.db3")))
        reader = writer.api.SequentialReader()
        reader.open(writer.api.StorageOptions(uri=str(writer.path), storage_id="sqlite3"),
                    writer.api.ConverterOptions("cdr", "cdr"))
        replayed = []
        while reader.has_next():
            replayed.append(reader.read_next()[0])
        self.assertEqual(set(replayed), set(TOPICS))

    def test_missing_imu_marks_a_recording_incomplete(self):
        writer = BagSession(self.root / "missing", demo=True)
        source = DemoSource(self.intrinsic)
        for topic, message in source.messages.items():
            if topic != "/livox/imu":
                writer.write(topic, serialize_message(message))
        self.assertFalse(writer.close()["complete"])

    def test_output_is_never_overwritten_and_folders_are_unique(self):
        a = BagSession(self.root / "unique", demo=True)
        b = BagSession(self.root / "unique", demo=True)
        self.assertNotEqual(a.path, b.path)
        a.close()
        b.close()
        self.assertNotEqual(a.path, b.path)

    def test_latest_bag_delete_removes_only_the_confirmed_gui_bag(self):
        a = BagSession(self.root / "deletion", demo=True)
        a.close()
        b = BagSession(self.root / "deletion", demo=True)
        b.close()
        latest = find_latest_bag(self.root / "deletion")
        self.assertEqual(latest["path"], str(b.path))
        delete_confirmed_bag(self.root / "deletion", latest["path"], latest["session_id"])
        self.assertFalse(b.path.exists())
        self.assertTrue(a.path.exists())

    def test_active_bag_and_old_confirmation_cannot_be_deleted(self):
        root = self.root / "protected"
        a = BagSession(root, demo=True)
        info = find_latest_bag(root)
        with self.assertRaisesRegex(ValueError, "still being recorded"):
            delete_confirmed_bag(root, info["path"], info["session_id"])
        a.close()
        old = find_latest_bag(root)
        b = BagSession(root, demo=True)
        b.close()
        with self.assertRaisesRegex(ValueError, "latest bag changed"):
            delete_confirmed_bag(root, old["path"], old["session_id"])
        self.assertTrue(a.path.exists())

    def test_unowned_directories_and_symlinks_are_never_deleted(self):
        root = self.root / "safety"
        root.mkdir()
        unknown = root / "capture_unknown"
        unknown.mkdir()
        (unknown / "metadata.yaml").write_text("not a GUI-owned recording")
        with self.assertRaises(ValueError):
            delete_confirmed_bag(root, unknown, "fake")
        self.assertTrue(unknown.exists())
        outside = self.root / "outside"
        outside.mkdir()
        link = root / "capture_link"
        link.symlink_to(outside)
        with self.assertRaises(ValueError):
            delete_confirmed_bag(root, link, "fake")
        self.assertTrue(outside.exists())

    def test_recording_is_gated_on_all_streams(self):
        engine = CaptureEngine(lambda *_: None, demo=True)
        engine.state = "running"
        with self.assertRaisesRegex(RuntimeError, "live LiDAR, camera, IMU"):
            engine._start_recording(self.root / "not_created")
        self.assertFalse((self.root / "not_created").exists())

    def test_incorrect_camera_info_cannot_enable_recording(self):
        engine = CaptureEngine(lambda *_: None, demo=True)
        engine.state = "running"
        source = DemoSource(self.intrinsic)
        engine.intrinsic = source.intrinsic
        for _ in range(2):
            for topic, message in source.messages.items():
                engine._receive(topic, serialize_message(message))
        self.assertTrue(engine._snapshot()["ready"])
        info = source.messages["/camera/camera_info"]
        info.width += 1
        engine._receive("/camera/camera_info", serialize_message(info))
        self.assertFalse(engine._snapshot()["ready"])
        self.assertIn("intrinsics", engine.info_error)

    def test_stop_sensors_finalizes_bag_before_signalling_owned_process_group(self):
        order = []
        engine = CaptureEngine(lambda *_: None)
        writer = SimpleNamespace(path=self.root / "bag", started=time.monotonic(), bytes=1, counts={})
        def close(reason, complete):
            order.append("bag_closed")
            return dict(complete=True, messages={}, duration_seconds=1)
        writer.close = close
        engine.writer, engine.recording_state = writer, "recording"
        engine.process = SimpleNamespace(pid=1234567)
        with patch("sensor_capture_core.stop_process", side_effect=lambda _: order.append("sensors_stopped")), \
                patch("sensor_capture_core.os.killpg") as kill:
            engine._stop_sensors()
            kill.assert_called_once()
            self.assertEqual(kill.call_args.args[0], 1234567)
        self.assertEqual(order, ["bag_closed", "sensors_stopped"])
        self.assertEqual(engine.state, "stopped")

    def test_demo_worker_records_and_shutdown_finalizes_bag(self):
        events, lock = [], threading.Lock()
        def emit(kind, value):
            with lock:
                events.append((kind, value))
        def wait_for(predicate, timeout=6):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                with lock:
                    copy = list(events)
                if predicate(copy):
                    return copy
                time.sleep(.01)
            self.fail("Timed out waiting for the capture worker")
        engine = CaptureEngine(emit, demo=True)
        engine.start()
        try:
            engine.submit("start", CaptureConfig(workspace=str(self.root), output_root=str(self.root / "live")))
            wait_for(lambda e: any(k == "snapshot" and v["ready"] for k, v in e))
            engine.submit("record", str(self.root / "live"))
            wait_for(lambda e: any(k == "snapshot" and v["recording"] == "recording" for k, v in e))
            time.sleep(.25)
            engine.submit("shutdown")
            engine.join(timeout=6)
            self.assertFalse(engine.is_alive())
            summaries = [v for k, v in events if k == "saved"]
            self.assertEqual(len(summaries), 1)
            self.assertTrue(summaries[0]["complete"])
            self.assertEqual(summaries[0]["stop_reason"], "application_closed")
            self.assertGreater(summaries[0]["messages"]["/livox/imu"], 20)
            self.assertIsNone(engine.context)  # Demo never starts DDS or touches devices.
        finally:
            if engine.is_alive():
                engine.submit("shutdown")
                engine.join(timeout=6)


class DummyEngine:
    def __init__(self, emit, demo=False):
        self.emit, self.commands = emit, []
    def start(self):
        pass
    def submit(self, name, value=None):
        self.commands.append((name, value))
    def join(self, timeout=None):
        pass


class CameraTuningTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        make_workspace(self.root)
        self.events = []
        self.engine = CaptureEngine(lambda kind, value: self.events.append((kind, value)), demo=True)
        self.engine._start_sensors(CaptureConfig(workspace=str(self.root)), camera_only=True)
        for _ in range(2):
            for topic, message in self.engine.generator.messages.items():
                self.engine._receive(topic, serialize_message(message))

    def tearDown(self):
        self.temp.cleanup()

    def test_camera_preview_is_ready_without_lidar_but_cannot_record_full_sensor_bag(self):
        snapshot = self.engine._snapshot()
        self.assertTrue(snapshot["camera_ready"])
        self.assertFalse(snapshot["ready"])
        self.assertEqual(snapshot["rates"]["/livox/points"]["count"], 0)
        with self.assertRaisesRegex(RuntimeError, "live LiDAR"):
            self.engine._start_recording(str(self.root / "bags"))
        self.assertIsNone(self.engine.writer)

    def test_exposure_and_gain_cannot_change_during_recording(self):
        self.engine.recording_state = "recording"
        with self.assertRaisesRegex(RuntimeError, "Stop recording"):
            self.engine._apply_camera_settings(dict(exposure_us=5000, gain_db=6))
        self.assertEqual(self.engine.config.exposure_us, 10000)

    def prepare_hardware_readback(self):
        self.engine.demo = False
        response = SimpleNamespace(result=SimpleNamespace(successful=True))
        self.engine.camera_update = dict(exposure_us=5000., gain_db=6., accepted_at=None, deadline=5.,
                                        future=SimpleNamespace(done=lambda: True, result=lambda: response))
        self.engine.camera_settings = None
        self.engine._poll_camera_update(1.)

    def test_driver_ack_requires_fresh_matching_hardware_readback(self):
        self.prepare_hardware_readback()
        self.assertIsNotNone(self.engine.camera_update)
        self.assertEqual(self.engine.config.exposure_us, 10000)
        self.engine.camera_settings = dict(exposure_us=5006., gain_db=5.999, received=2.)
        self.engine._poll_camera_update(2.)
        self.assertIsNone(self.engine.camera_update)
        self.assertEqual(self.engine.config.exposure_us, 5000)
        result = next(value for kind, value in self.events if kind == "camera_update_result")
        self.assertTrue(result["successful"])

    def test_driver_ack_with_wrong_hardware_values_times_out_without_saving(self):
        self.prepare_hardware_readback()
        self.engine.camera_settings = dict(exposure_us=10000., gain_db=12., received=6.)
        self.engine._poll_camera_update(6.)
        result = next(value for kind, value in self.events if kind == "camera_update_result")
        self.assertFalse(result["successful"])
        self.assertIn("could not be confirmed", result["message"])
        self.assertEqual(self.engine.config.exposure_us, 10000)

    def test_preview_brightness_changes_without_changing_recorded_payload(self):
        import cv2
        import numpy as np
        from camera_preview import make_preview
        payload = self.engine.latest["/camera/image_raw"]
        before = bytes(payload)
        original = make_preview(payload)
        dimmed = make_preview(payload, .5)
        self.assertLess(dimmed["brightness"], original["brightness"])
        decoded = cv2.imdecode(np.frombuffer(dimmed["jpeg"], dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape, (240, 320, 3))
        self.assertEqual(payload, before)

    def test_auto_tune_blocks_manual_changes_and_full_sensor_recording(self):
        self.engine.mode = "sensors"
        for _ in range(2):
            for topic, message in self.engine.generator.messages.items():
                self.engine._receive(topic, serialize_message(message))
        self.engine._start_auto_tune()
        self.assertTrue(self.engine._snapshot()["camera_update_pending"])
        with self.assertRaisesRegex(RuntimeError, "Wait for Auto Tune"):
            self.engine._apply_camera_settings(dict(exposure_us=5000, gain_db=6))
        with self.assertRaisesRegex(RuntimeError, "Wait for the exposure/gain"):
            self.engine._start_recording(str(self.root / "bags"))
        self.assertIsNone(self.engine.writer)

    def test_stopping_auto_tune_cancels_without_a_success_result(self):
        self.engine._start_auto_tune()
        self.engine._stop_sensors()
        results = [value for kind, value in self.events if kind == "camera_update_result"]
        self.assertEqual(len(results), 1)
        self.assertFalse(results[0]["successful"])
        self.assertIsNone(self.engine.auto_tune)


class AutoTunePolicyTests(unittest.TestCase):
    def test_bright_and_dark_scenes_converge_with_bounded_exposure_and_gain(self):
        import math
        from camera_auto_tune import suggest_settings, TARGET_BRIGHTNESS
        for illumination in (.001, .01, .1, 1.):
            exposure, gain = 4000., 12.
            for _ in range(15):
                brightness = min(255., illumination * exposure * 10 ** (gain / 20))
                result = suggest_settings(brightness, exposure, gain)
                self.assertTrue(100 <= result["exposure_us"] <= 10000)
                self.assertTrue(0 <= result["gain_db"] <= 30)
                if result["done"]:
                    break
                exposure, gain = result["exposure_us"], result["gain_db"]
            self.assertTrue(result["done"], (illumination, result))
            self.assertFalse(result["limited"], (illumination, result))
            self.assertLessEqual(abs(brightness - TARGET_BRIGHTNESS), 8)

    def test_black_scene_stops_at_limits_and_reports_unreachable_brightness(self):
        from camera_auto_tune import suggest_settings
        exposure, gain = 10000., 12.
        for _ in range(12):
            result = suggest_settings(0., exposure, gain)
            exposure, gain = result["exposure_us"], result["gain_db"]
            if result["done"]:
                break
        self.assertTrue(result["done"])
        self.assertTrue(result["limited"])
        self.assertEqual((exposure, gain), (10000, 30))

    def test_auto_tune_prefers_lower_gain_and_rejects_invalid_readback(self):
        from camera_auto_tune import suggest_settings
        result = suggest_settings(110., 10000., 12.)
        self.assertLessEqual(result["gain_db"], 12.)
        self.assertLessEqual(result["exposure_us"], 10000)
        with self.assertRaises(ValueError):
            suggest_settings(float("nan"), 10000., 12.)


class GuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        cls.app.setStyleSheet(STYLE)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        # These regressions exercise the original editable controls. The field
        # wrapper intentionally synchronizes hidden editors and emits preview
        # commands; its runtime has separate tests in test_field_runtime.
        base_window = CaptureWindow.__bases__[0] if CaptureWindow.__name__ == "FieldWindow" else CaptureWindow
        self.window = base_window(self.root, self.root / "settings.json", demo=True, engine_factory=DummyEngine)

    def tearDown(self):
        self.window.shutdown_complete = True
        self.window.close()
        self.temp.cleanup()

    def snapshot(self, **kwargs):
        return dict(state="running", recording="idle", ready=True, rates={}, **kwargs)

    def test_buttons_follow_sensor_and_recording_state(self):
        self.assertTrue(self.window.start_button.isEnabled())
        self.assertFalse(self.window.record_button.isEnabled())
        self.window.apply_snapshot(self.snapshot())
        self.assertFalse(self.window.start_button.isEnabled())
        self.assertTrue(self.window.stop_button.isEnabled())
        self.assertTrue(self.window.record_button.isEnabled())
        self.assertFalse(self.window.connection_group.isEnabled())
        self.window.apply_snapshot(dict(self.snapshot(), recording="recording"))
        self.assertFalse(self.window.record_button.isEnabled())
        self.assertTrue(self.window.stop_record_button.isEnabled())
        self.assertTrue(self.window.stop_button.isEnabled())
        self.assertFalse(self.window.storage_group.isEnabled())

    def test_missing_stream_disables_record_button(self):
        self.window.apply_snapshot(dict(self.snapshot(), ready=False))
        self.assertFalse(self.window.record_button.isEnabled())

    def test_double_start_does_not_queue_two_launches(self):
        self.window.start_button.click()
        self.window.start_button.click()
        self.assertEqual([name for name, _ in self.window.engine.commands if name != "select_output"], ["start"])

    def test_both_stop_buttons_require_yes_before_enqueuing_stop(self):
        self.window.apply_snapshot(self.snapshot())
        before = len(self.window.engine.commands)
        with patch.object(self.window, "confirm_action", return_value=False):
            self.window.stop_button.click()
        self.assertEqual(len(self.window.engine.commands), before)
        self.assertEqual(self.window.last_snapshot["state"], "running")
        with patch.object(self.window, "confirm_action", return_value=True):
            self.window.stop_button.click()
        self.assertEqual(self.window.engine.commands[-1][0], "stop")
        self.window.apply_snapshot(dict(self.snapshot(), recording="recording"))
        before = len(self.window.engine.commands)
        with patch.object(self.window, "confirm_action", return_value=False):
            self.window.stop_record_button.click()
        self.assertEqual(len(self.window.engine.commands), before)
        self.assertEqual(self.window.last_snapshot["recording"], "recording")
        with patch.object(self.window, "confirm_action", return_value=True):
            self.window.stop_record_button.click()
        self.assertEqual(self.window.engine.commands[-1][0], "stop_record")

    def test_delete_button_requires_yes_and_is_disabled_during_recording(self):
        info = dict(path=str(self.root / "demo_2026-11-23_10-00-00__15.0s"), session_id="fake",
                    duration_seconds=15., file_size_bytes=1024)
        self.window.apply_snapshot(dict(self.snapshot(), deletable_bag=info))
        self.assertTrue(self.window.delete_button.isEnabled())
        before = len(self.window.engine.commands)
        with patch.object(self.window, "confirm_action", return_value=False):
            self.window.delete_button.click()
        self.assertEqual(len(self.window.engine.commands), before)
        with patch.object(self.window, "confirm_action", return_value=True):
            self.window.delete_button.click()
        self.assertEqual(self.window.engine.commands[-1], ("delete", info))
        self.window.apply_snapshot(dict(self.snapshot(), recording="recording", deletable_bag=info))
        self.assertFalse(self.window.delete_button.isEnabled())

    def test_confirmation_defaults_to_no_with_touch_sized_yes_no_buttons(self):
        def check(box):
            self.assertIs(box.defaultButton(), box.button(QtWidgets.QMessageBox.No))
            self.assertIs(box.escapeButton(), box.button(QtWidgets.QMessageBox.No))
            self.assertEqual(box.button(QtWidgets.QMessageBox.Yes).text(), "Yes")
            self.assertGreaterEqual(box.button(QtWidgets.QMessageBox.Yes).minimumHeight(), 48)
            return QtWidgets.QMessageBox.No
        with patch.object(QtWidgets.QMessageBox, "exec_", check):
            self.assertFalse(self.window.confirm_action("Confirm", "Example action?"))

    def test_closing_requests_graceful_shutdown_without_blocking(self):
        self.window.close()
        self.assertTrue(self.window.closing)
        self.assertEqual(self.window.engine.commands[-1][0], "shutdown")
        self.assertFalse(self.window.start_button.isEnabled())

    def test_accidental_window_close_can_be_cancelled_while_running(self):
        self.window.apply_snapshot(self.snapshot())
        before = len(self.window.engine.commands)
        with patch.object(self.window, "confirm_action", return_value=False):
            self.window.close()
        self.assertFalse(self.window.closing)
        self.assertEqual(len(self.window.engine.commands), before)

    def test_touch_buttons_are_large_and_small_screen_layout_fits(self):
        self.window.resize(1024, 600)
        self.window.show()
        self.app.processEvents()
        for button in [self.window.start_button, self.window.stop_button,
                       self.window.record_button, self.window.stop_record_button]:
            self.assertGreaterEqual(button.height(), 48)
        self.assertLessEqual(self.window.minimumSizeHint().height(), 600)

    def test_preview_stop_requires_confirmation_and_cannot_stop_full_session(self):
        self.window.apply_snapshot(dict(self.snapshot(mode="camera"), state="starting"))
        self.window.apply_snapshot(self.snapshot(mode="camera", camera_ready=True))
        self.assertIn("live", self.window.tuning_status.text())
        self.assertFalse(self.window.record_button.isEnabled())
        with patch.object(self.window, "confirm_action", return_value=False):
            before = len(self.window.engine.commands)
            self.window.stop_preview_button.click()
            self.assertEqual(len(self.window.engine.commands), before)
        with patch.object(self.window, "confirm_action", return_value=True):
            self.window.stop_preview_button.click()
            self.assertEqual(self.window.engine.commands[-1][0], "stop")
        self.window.apply_snapshot(self.snapshot(mode="sensors", camera_ready=True))
        self.assertFalse(self.window.stop_preview_button.isEnabled())

    def test_live_camera_settings_save_only_after_hardware_confirmation(self):
        self.window.save_settings()
        original = json.loads(self.window.settings_file.read_text())
        self.window.apply_snapshot(self.snapshot(camera_ready=True))
        self.window.exposure_edit.setValue(5000)
        self.window.gain_edit.setValue(6)
        self.window.apply_camera_button.click()
        self.assertTrue(self.window.camera_apply_pending)
        self.assertFalse(self.window.record_button.isEnabled())
        self.assertEqual(json.loads(self.window.settings_file.read_text()), original)
        self.window.on_event("camera_update_result", dict(successful=False, message="Camera rejected settings"))
        self.assertEqual(json.loads(self.window.settings_file.read_text()), original)
        self.window.apply_camera_button.click()
        self.window.on_event("camera_update_result", dict(successful=True, message="Camera confirmed settings", exposure_us=5000, gain_db=6))
        saved = json.loads(self.window.settings_file.read_text())
        self.assertEqual(saved["exposure_us"], 5000)
        self.assertEqual(saved["gain_db"], 6)
        self.window.apply_snapshot(dict(self.snapshot(camera_ready=True), recording="recording"))
        self.assertFalse(self.window.tuning_controls.isEnabled())

    def test_unapplied_camera_changes_disable_recording_and_tuning_tab_fits_touchscreen(self):
        self.window.apply_snapshot(self.snapshot(camera_ready=True, camera_requested_settings=dict(exposure_us=10000, gain_db=12)))
        self.assertTrue(self.window.record_button.isEnabled())
        self.window.gain_edit.setValue(6)
        self.assertFalse(self.window.record_button.isEnabled())
        self.window.tabs.setCurrentIndex(self.window.camera_tab_index)
        self.window.resize(1024, 600)
        self.window.show()
        self.app.processEvents()
        for button in (self.window.start_preview_button, self.window.stop_preview_button, self.window.apply_camera_button):
            self.assertGreaterEqual(button.height(), 48)
        self.assertLessEqual(self.window.minimumSizeHint().height(), 600)

    def test_auto_tune_saves_only_final_confirmed_values_and_reloads_for_capture(self):
        self.window.save_settings()
        original = self.window.settings_file.read_text()
        self.window.apply_snapshot(self.snapshot(camera_ready=True))
        self.window.auto_camera_button.click()
        self.assertEqual(self.window.engine.commands[-1][0], "auto_camera")
        self.assertFalse(self.window.auto_camera_button.isEnabled())
        self.assertFalse(self.window.record_button.isEnabled())
        self.assertEqual(self.window.settings_file.read_text(), original)
        self.window.on_event("camera_update_result", dict(successful=True, automatic=True,
                             message="Auto Tune finished", exposure_us=20000., gain_db=4.2))
        saved = json.loads(self.window.settings_file.read_text())
        self.assertEqual((saved["exposure_us"], saved["gain_db"]), (20000, 4.2))
        reloaded = CaptureWindow(self.root, self.window.settings_file, demo=True, engine_factory=DummyEngine)
        try:
            self.assertEqual((reloaded.config().exposure_us, reloaded.config().gain_db), (20000, 4.2))
        finally:
            reloaded.shutdown_complete = True
            reloaded.close()

    def test_auto_tune_is_disabled_during_recording_and_failure_does_not_save(self):
        self.window.save_settings()
        original = self.window.settings_file.read_text()
        self.window.apply_snapshot(dict(self.snapshot(camera_ready=True), recording="recording"))
        self.assertFalse(self.window.auto_camera_button.isEnabled())
        self.window.apply_snapshot(self.snapshot(camera_ready=True))
        self.window.auto_camera_button.click()
        self.window.on_event("camera_update_result", dict(successful=False, automatic=True, message="No camera readback"))
        self.assertEqual(self.window.settings_file.read_text(), original)

    def test_complete_auto_tune_saves_frozen_settings_used_in_bag_summary(self):
        make_workspace(self.root)
        settings_file = self.root / "auto_settings.json"
        window = CaptureWindow(self.root, settings_file, demo=True)
        results = []
        window.bridge.event.connect(lambda kind, value: results.append(value) if kind == "camera_update_result" else None)
        def wait_for(predicate, timeout=10):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                self.app.processEvents()
                if predicate():
                    return
                time.sleep(.01)
            self.fail("Auto Tune worker timed out: " + window.tuning_status.text())
        try:
            window.output_edit.setText(str(self.root / "bags"))
            window.exposure_edit.setValue(4000)
            window.gain_edit.setValue(0)
            window.tabs.setCurrentIndex(window.camera_tab_index)
            window.start_camera_preview()
            wait_for(lambda: window.last_snapshot.get("camera_ready"))
            before = settings_file.read_text()
            window.auto_camera_button.click()
            wait_for(lambda: bool(results))
            self.assertEqual(len(results), 1)  # Intermediate parameter updates never save UI settings.
            self.assertTrue(results[0]["successful"], results[0])
            self.assertFalse(results[0]["limited"], results[0])
            self.assertLessEqual(abs(results[0]["brightness"] - 110), 8)
            saved = json.loads(settings_file.read_text())
            self.assertNotEqual(settings_file.read_text(), before)
            self.assertTrue(100 <= saved["exposure_us"] <= 20000)
            self.assertTrue(0 <= saved["gain_db"] <= 30)
            writer = BagSession(self.root / "saved_config_bag", demo=True, config=saved)
            source = DemoSource(window.engine.intrinsic)
            for topic, message in source.messages.items():
                writer.write(topic, serialize_message(message))
            summary = writer.close()
            self.assertTrue(summary["complete"])
            self.assertEqual(summary["settings"]["exposure_us"], saved["exposure_us"])
            self.assertEqual(summary["settings"]["gain_db"], saved["gain_db"])
        finally:
            window.request_shutdown()
            wait_for(lambda: window.shutdown_complete)
            window.close()

    def test_overlay_preferences_do_not_save_unapplied_gain_and_fit_touchscreen(self):
        self.window.save_settings()
        self.window.apply_snapshot(self.snapshot(camera_ready=True, camera_requested_settings=dict(exposure_us=10000, gain_db=12)))
        self.window.gain_edit.setValue(6)
        self.window.overlay_check.setChecked(True)
        self.window.apply_overlay_settings()
        self.assertEqual(self.window.engine.commands[-1][0], "overlay_settings")
        self.window.on_event("overlay_settings_result", dict(successful=True, enabled=True, overlay_near_m=.5, overlay_far_m=10.))
        saved = json.loads(self.window.settings_file.read_text())
        self.assertTrue(saved["overlay_enabled"])
        self.assertEqual(saved["gain_db"], 12)
        self.window.tabs.setCurrentIndex(self.window.camera_tab_index)
        self.window.resize(1024, 600)
        self.window.show()
        self.app.processEvents()
        self.assertFalse(self.window.distance_legend.isHidden())
        self.assertLessEqual(self.window.minimumSizeHint().height(), 600)


if __name__ == "__main__":
    unittest.main()
