"""Geometry, timing, raw-data preservation and optional sensor ownership."""
import struct
import unittest
from unittest.mock import Mock, patch

import numpy as np
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2, PointField

from camera_preview import make_preview
from lidar_overlay import LidarProjector, closest_cloud, pointcloud_xyz, range_palette_rgb
from sensor_capture_core import CaptureEngine, CaptureConfig, DemoSource


def intrinsic():
    return dict(image_width=320, image_height=240, distortion_model="equidistant",
                camera_matrix=dict(data=[100., 0., 160., 0., 100., 120., 0., 0., 1.]),
                distortion_coefficients=dict(data=[0., 0., 0., 0.]))


class OverlayTests(unittest.TestCase):
    def test_organized_cloud_reads_big_endian_offsets_and_row_padding(self):
        data = bytearray(144)
        expected = []
        for row in range(2):
            for col in range(2):
                xyz = (float(row + 1), float(col + 2), float(row + col + 3))
                struct.pack_into(">ddd", data, row * 72 + col * 32 + 4, *xyz)
                expected.append(xyz)
        cloud = PointCloud2(width=2, height=2, point_step=32, row_step=72, is_bigendian=True,
                           fields=[PointField(name=name, offset=4 + index * 8, datatype=8, count=1)
                                   for index, name in enumerate(("x", "y", "z"))], data=bytes(data))
        np.testing.assert_allclose(pointcloud_xyz(cloud), expected)

    def test_fisheye_projection_uses_angle_and_rejects_behind_camera_and_out_of_range(self):
        projector = LidarProjector(intrinsic(), np.eye(4))
        pixels, ranges, _ = projector.project([[1, 0, 1], [0, 0, -1], [0, 0, 20], [float("nan"), 0, 1]], .5, 10.)
        self.assertEqual(len(pixels), 1)
        np.testing.assert_allclose(pixels[0], [160 + 100 * np.pi / 4, 120])
        self.assertAlmostEqual(ranges[0], np.sqrt(2))

    def test_extrinsic_direction_and_distance_are_measured_from_lidar(self):
        transform = np.array([[0., -1., 0., .2], [1., 0., 0., -.1], [0., 0., 1., .3], [0., 0., 0., 1.]])
        projector = LidarProjector(intrinsic(), transform)
        xyz = transform[:3, :3].T @ (np.array([0., 0., 2.]) - transform[:3, 3])
        pixels, ranges, depths = projector.project([xyz], .1, 10.)
        np.testing.assert_allclose(pixels, [[160., 120.]])
        self.assertAlmostEqual(ranges[0], np.linalg.norm(xyz))
        self.assertAlmostEqual(depths[0], 2.)

    def test_invalid_extrinsic_is_rejected_instead_of_using_identity(self):
        transform = np.eye(4)
        transform[0, 0] = 2
        with self.assertRaisesRegex(ValueError, "rigid transform"):
            LidarProjector(intrinsic(), transform)

    def test_nearest_receive_time_match_expires(self):
        history = [(1., b"old"), (1.1, b"near")]
        self.assertEqual(closest_cloud(history, 1.08, 1.2)[1], b"near")
        self.assertIsNone(closest_cloud(history, 2., 2.))
        self.assertIsNone(closest_cloud(history, 1.08, 2.))
        self.assertIsNone(closest_cloud(history, None, 1.2))

    def test_overlay_preserves_raw_image_cloud_and_exposure_metering(self):
        source = DemoSource(intrinsic())
        image_data = bytes(source.messages["/camera/image_raw"].data)
        cloud_data = bytes(source.messages["/livox/points"].data)
        raw = serialize_message(source.messages["/camera/image_raw"])
        cloud = serialize_message(source.messages["/livox/points"])
        original = make_preview(raw)
        overlay = dict(projector=LidarProjector(source.intrinsic, np.eye(4)), cloud=cloud,
                       near=.5, far=10., status="Live")
        rendered = make_preview(raw, overlay=overlay)
        self.assertGreater(rendered["overlay"]["points"], 0)
        self.assertNotEqual(rendered["jpeg"], original["jpeg"])
        for field in ("brightness", "highlights_percent", "shadows_percent"):
            self.assertEqual(rendered[field], original[field])
        # CDR alignment padding can differ on reserialization; compare actual data.
        self.assertEqual(bytes(source.messages["/camera/image_raw"].data), image_data)
        self.assertEqual(bytes(source.messages["/livox/points"].data), cloud_data)

    def test_wrong_frame_keeps_camera_preview_and_shows_overlay_error(self):
        source = DemoSource(intrinsic())
        source.messages["/livox/points"].header.frame_id = "different_lidar"
        result = make_preview(serialize_message(source.messages["/camera/image_raw"]), overlay=dict(
            projector=LidarProjector(source.intrinsic, np.eye(4)), cloud=serialize_message(source.messages["/livox/points"]),
            near=.5, far=10., status="Live"))
        self.assertIn("frame does not match", result["overlay"]["status"])
        self.assertEqual(result["overlay"]["points"], 0)
        self.assertTrue(result["jpeg"])

    def test_range_legend_matches_near_red_far_blue_palette(self):
        palette = range_palette_rgb()
        self.assertGreater(int(palette[0, 0]), int(palette[0, 2]))
        self.assertGreater(int(palette[-1, 2]), int(palette[-1, 0]))

    def test_disabling_optional_lidar_does_not_stop_camera_or_main_sensor_process(self):
        engine = CaptureEngine(lambda *_: None)
        engine.state, engine.mode = "running", "camera"
        engine.process = Mock()
        camera = engine.process
        lidar = engine.overlay_lidar = Mock()
        engine._set_overlay_settings(dict(workspace=engine.config.workspace, overlay_enabled=False, overlay_near_m=.5, overlay_far_m=10.))
        lidar.stop.assert_called_once()
        self.assertIs(engine.process, camera)
        self.assertEqual(engine.state, "running")
        self.assertFalse(camera.method_calls)

    def test_lidar_start_failure_keeps_camera_running(self):
        engine = CaptureEngine(lambda *_: None)
        engine.state, engine.mode = "running", "camera"
        engine.config = CaptureConfig(overlay_enabled=True).normalized()
        engine.node = Mock()
        engine.node.count_publishers.return_value = 0
        with patch("lidar_preview.PreviewLidar", side_effect=RuntimeError("Ethernet unavailable")):
            engine._start_overlay_lidar()
        self.assertEqual(engine.state, "running")
        self.assertIsNone(engine.overlay_lidar)
        self.assertIn("Ethernet unavailable", engine.overlay_error)


if __name__ == "__main__":
    unittest.main()
