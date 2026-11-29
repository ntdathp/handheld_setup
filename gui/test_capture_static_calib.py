"""Offline guards against recording data unsuitable for this calibration."""
from pathlib import Path
import json
import unittest
from unittest.mock import Mock, patch
import errno
import os

from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from capture_static_calib import (StreamState, check_lidar_network, lidar_bind_targets,
                                 default_workspace, load_intrinsics, sdk_startup_error, select_lidar_host)

WORKSPACE = default_workspace()


class LidarNetworkSelection(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((WORKSPACE /
            "src/livox_ros_driver2/config/MID360s_config.json").read_text())
        self.interfaces = [
            {"ifname": "enp2s0", "addr_info": [
                {"family": "inet", "local": "192.168.1.50", "prefixlen": 24}]},
            {"ifname": "wlp0", "addr_info": [
                {"family": "inet", "local": "10.0.0.20", "prefixlen": 24}]},
        ]

    def test_stale_host_ip_selects_actual_ethernet_without_changing_source(self):
        effective, device = select_lidar_host(self.config, self.interfaces)
        self.assertEqual(device, "enp2s0")
        self.assertEqual(effective["Mid360s"]["host_net_info"][0]["host_ip"], "192.168.1.50")
        self.assertEqual(self.config["Mid360s"]["host_net_info"][0]["host_ip"], "192.168.1.5")
        self.assertEqual(effective["lidar_configs"], self.config["lidar_configs"])

    def test_missing_subnet_or_ambiguous_routes_require_explicit_choice(self):
        with self.assertRaisesRegex(ValueError, "is not assigned"):
            select_lidar_host(self.config, self.interfaces[1:])
        self.interfaces[1]["addr_info"][0]["local"] = "192.168.1.40"
        with self.assertRaisesRegex(ValueError, "is not assigned"):
            select_lidar_host(self.config, self.interfaces)
        effective, device = select_lidar_host(self.config, self.interfaces, "192.168.1.50")
        self.assertEqual(device, "enp2s0")

    def test_cannot_bind_to_unassigned_explicit_ip(self):
        with self.assertRaisesRegex(ValueError, "is not assigned"):
            select_lidar_host(self.config, self.interfaces, "192.168.1.99")

    def test_debug_and_broadcast_port_conflicts_are_checked(self):
        targets = lidar_bind_targets(self.config)
        self.assertIn(("0.0.0.0", 44332), targets)
        self.assertIn(("0.0.0.0", 56201), targets)
        probe = Mock()
        probe.__enter__ = Mock(return_value=probe)
        probe.__exit__ = Mock(return_value=False)
        def bind(target):
            if target == ("0.0.0.0", 56201):
                raise OSError(errno.EADDRINUSE, "Address already in use")
        probe.bind.side_effect = bind
        ip_result = Mock(returncode=0, stdout=json.dumps(self.interfaces), stderr="")
        with patch("capture_static_calib.subprocess.run", return_value=ip_result), \
                patch("capture_static_calib.socket.socket", return_value=probe), \
                patch("capture_static_calib.port_owner", return_value="old-sdk pid=123"):
            with self.assertRaisesRegex(RuntimeError, "56201.*already in use"):
                check_lidar_network(self.config)

    def test_traced_sdk_error_keeps_bind_address_port_and_errno(self):
        detail = 'bind(7, {sa_family=AF_INET, sin_port=htons(44332), sin_addr=inet_addr("192.168.1.200")}, 16) = -1 EADDRINUSE (Address already in use)'
        error = sdk_startup_error(detail + "\nFailed to init livox lidar sdk.\n")
        self.assertIn(detail, error)
        self.assertIsNone(sdk_startup_error(detail))


class CaptureGuards(unittest.TestCase):
    def setUp(self):
        self.intrinsic = load_intrinsics(WORKSPACE /
            "src/livox_pointcloud_bridge/config/flir_raw_fisheye.yaml")
        self.state = StreamState(self.intrinsic)
        self.info = CameraInfo(
            width=self.intrinsic["image_width"], height=self.intrinsic["image_height"],
            distortion_model=self.intrinsic["distortion_model"],
            k=self.intrinsic["camera_matrix"]["data"],
            d=self.intrinsic["distortion_coefficients"]["data"],
        )
        self.image = Image(width=self.info.width, height=self.info.height,
                           encoding="bayer_rggb8", step=self.info.width,
                           data=bytes(self.info.width * self.info.height))
        self.cloud = PointCloud2(width=1, height=1, point_step=16, row_step=16,
                                fields=[PointField(name=n, offset=i*4,
                                        datatype=PointField.FLOAT32, count=1)
                                        for i, n in enumerate(["x", "y", "z", "intensity"])],
                                data=bytes(16))

    def test_empty_lidar_and_no_intrinsics_cannot_start_recording(self):
        self.assertFalse(self.state.observe("/livox/points", PointCloud2(), 10.0))
        for _ in range(5):
            self.state.observe("/camera/image_raw", self.image, 10.0)
            self.state.observe("/livox/points", self.cloud, 10.0)
        self.assertFalse(self.state.ready(10.1))
        self.state.observe("/camera/camera_info", self.info, 10.0)
        self.assertTrue(self.state.ready(10.1))
        self.assertFalse(self.state.ready(11.1))
        self.assertEqual(set(self.state.stale(12.1)),
                         {"/camera/image_raw", "/camera/camera_info", "/livox/points"})

    def test_changed_roi_or_missing_pixel_data_is_rejected(self):
        self.image.width //= 2
        with self.assertRaisesRegex(ValueError, "ROI/binning"):
            self.state.observe("/camera/image_raw", self.image, 10.0)
        self.image.width = self.info.width
        self.image.data = b""
        with self.assertRaisesRegex(ValueError, "incomplete pixel data"):
            self.state.observe("/camera/image_raw", self.image, 10.0)

    def test_wrong_intrinsics_are_rejected(self):
        self.info.k[0] = 0.0
        with self.assertRaisesRegex(ValueError, "intrinsic"):
            self.state.observe("/camera/camera_info", self.info, 10.0)

    def test_points_without_intensity_are_rejected(self):
        self.cloud.fields.pop()
        with self.assertRaisesRegex(ValueError, "intensity"):
            self.state.observe("/livox/points", self.cloud, 10.0)

    def test_camera_parameter_mappings_match_installed_driver(self):
        import yaml
        from ament_index_python.packages import get_package_share_directory
        original = yaml.safe_load((Path(get_package_share_directory("spinnaker_camera_driver")) /
                                   "config/blackfly_s.yaml").read_text())
        selected = yaml.safe_load(Path(__file__).with_name("blackfly_s_static.yaml").read_text())
        original = {p["name"]: p for p in original["parameters"]}
        for parameter in selected["parameters"]:
            self.assertEqual(parameter, original[parameter["name"]])
        names = [p["name"] for p in selected["parameters"]]
        self.assertLess(names.index("trigger_mode"), names.index("frame_rate_enable"))


if __name__ == "__main__":
    unittest.main()
