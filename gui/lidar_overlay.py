"""Project LiDAR ranges into raw camera images without altering recorded data."""
from pathlib import Path

import cv2
import numpy as np
import yaml


def range_palette_rgb():
    """Near red to far blue; shared by the point renderer and metre legend."""
    values = np.arange(255, -1, -1, dtype=np.uint8).reshape(-1, 1)
    return cv2.applyColorMap(values, cv2.COLORMAP_TURBO)[:, 0, ::-1].copy()


def pointcloud_xyz(message, limit=30000):
    """Respect PointCloud2 field offsets, endian flags and organized row padding."""
    width, height, step = int(message.width), int(message.height), int(message.point_step)
    if width == 0 or height == 0:
        return np.empty((0, 3), dtype=np.float64)
    row = int(message.row_step)
    if step <= 0 or row < width * step or len(message.data) < row * height:
        raise ValueError("Invalid LiDAR point-cloud layout")
    formats = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    fields = {field.name: field for field in message.fields}
    names, types, offsets = [], [], []
    for name in ("x", "y", "z"):
        field = fields.get(name)
        if field is None or field.count != 1 or field.datatype not in formats:
            raise ValueError("LiDAR cloud must contain scalar x, y and z fields")
        dtype = np.dtype((">" if message.is_bigendian else "<") + formats[field.datatype])
        if field.offset < 0 or field.offset + dtype.itemsize > step:
            raise ValueError("LiDAR coordinate offset is outside point_step")
        names.append(name)
        types.append(dtype)
        offsets.append(field.offset)
    dtype = np.dtype(dict(names=names, formats=types, offsets=offsets, itemsize=step))
    points = np.ndarray((height, width), dtype=dtype, buffer=message.data, strides=(row, step))
    stride = max(1, (width * height + limit - 1) // limit)
    return np.column_stack([points[name].reshape(-1)[::stride] for name in names]).astype(np.float64)


def closest_cloud(history, image_time, now, tolerance=.25):
    if not history or image_time is None:
        return None
    selected = min(history, key=lambda item: abs(item[0] - image_time))
    if abs(selected[0] - image_time) > tolerance or now - selected[0] > .5:
        return None
    return selected


class LidarProjector:
    def __init__(self, intrinsic, transform, lidar_frame="livox_frame", camera_frame="camera_optical_frame", label="Provisional calibration"):
        self.width, self.height = int(intrinsic["image_width"]), int(intrinsic["image_height"])
        self.k = np.asarray(intrinsic["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        self.d = np.asarray(intrinsic["distortion_coefficients"]["data"], dtype=np.float64)
        self.model = intrinsic["distortion_model"]
        if self.model not in ("equidistant", "plumb_bob", "rational_polynomial"):
            raise ValueError("Unsupported overlay camera distortion model: " + self.model)
        if self.model == "equidistant" and self.d.size != 4:
            raise ValueError("Fisheye overlay requires four distortion coefficients")
        pose = np.asarray(transform, dtype=np.float64)
        if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                or not np.allclose(pose[3], (0, 0, 0, 1), atol=1e-6)
                or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-4)
                or not np.isclose(np.linalg.det(pose[:3, :3]), 1, atol=1e-4)):
            raise ValueError("Overlay requires a valid T_camera_lidar rigid transform")
        self.rotation, self.translation = pose[:3, :3], pose[:3, 3]
        self.lidar_frame, self.camera_frame, self.label = lidar_frame, camera_frame, label
        self.colours_bgr = range_palette_rgb()[:, ::-1]

    @classmethod
    def from_workspace(cls, workspace, intrinsic, demo=False):
        if demo:
            return cls(intrinsic, np.eye(4), label="Demo projection")
        path = Path(workspace) / "config/extrinsic_provisional.yaml"
        data = yaml.safe_load(path.read_text())
        if data.get("units") != "metres":
            raise ValueError("Overlay extrinsic must use metres")
        camera = data.get("camera", {})
        k = intrinsic["camera_matrix"]["data"]
        if (camera.get("camera_model") != intrinsic["distortion_model"]
                or not np.allclose(camera.get("intrinsics", []), [k[0], k[4], k[2], k[5]])
                or not np.allclose(camera.get("distortion_coeffs", []), intrinsic["distortion_coefficients"]["data"])):
            raise ValueError("Overlay calibration does not match the selected camera intrinsics")
        label = "Provisional calibration" if data.get("status", "").startswith("provisional") else "Saved calibration"
        return cls(intrinsic, data["T_camera_lidar"], data["lidar_frame"], data["camera_frame"], label)

    def project(self, xyz, near, far):
        xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
        ranges = np.linalg.norm(xyz, axis=1)
        valid = np.isfinite(xyz).all(axis=1) & (ranges >= near) & (ranges <= far)
        camera = xyz[valid] @ self.rotation.T + self.translation
        ranges = ranges[valid]
        front = camera[:, 2] > .05
        camera, ranges = camera[front], ranges[front]
        if not len(camera):
            return np.empty((0, 2)), ranges, np.empty(0)
        project = cv2.fisheye.projectPoints if self.model == "equidistant" else cv2.projectPoints
        pixels = project(camera.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.k, self.d)[0].reshape(-1, 2)
        inside = (np.isfinite(pixels).all(axis=1) & (pixels[:, 0] >= 0) & (pixels[:, 0] < self.width)
                  & (pixels[:, 1] >= 0) & (pixels[:, 1] < self.height))
        return pixels[inside], ranges[inside], np.linalg.norm(camera[inside], axis=1)

    def draw(self, image, cloud, near, far, camera_frame):
        if cloud.header.frame_id.lstrip("/") != self.lidar_frame.lstrip("/"):
            raise ValueError("LiDAR frame does not match the overlay extrinsic")
        if camera_frame.lstrip("/") != self.camera_frame.lstrip("/"):
            raise ValueError("Camera frame does not match the overlay extrinsic")
        pixels, ranges, depths = self.project(pointcloud_xyz(cloud), near, far)
        height, width = image.shape[:2]
        pixels = np.floor(pixels * (width / self.width, height / self.height)).astype(np.int32)
        # Keep the closest projected return per preview pixel before drawing dots.
        if len(pixels):
            order = np.argsort(depths, kind="stable")
            _, first = np.unique(pixels[order, 1] * width + pixels[order, 0], return_index=True)
            selected = order[first]
            pixels, ranges, depths = pixels[selected], ranges[selected], depths[selected]
        indices = np.clip(np.rint((ranges - near) / (far - near) * 255), 0, 255).astype(np.uint8)
        colours = self.colours_bgr[indices]
        # Draw far first: nearer returns also win when neighbouring dots overlap.
        order = np.argsort(-depths, kind="stable")
        for dx, dy in ((0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)):
            x, y = pixels[order, 0] + dx, pixels[order, 1] + dy
            keep = (x >= 0) & (x < width) & (y >= 0) & (y < height)
            image[y[keep], x[keep]] = colours[order][keep]
        return len(pixels)
