"""Small camera previews for Qt; full-resolution bag payloads stay untouched."""


def make_preview(payload, demo_scale=1.0, overlay=None):
    import cv2
    import numpy as np
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image

    message = deserialize_message(payload, Image)
    image = CvBridge().imgmsg_to_cv2(message, "bgr8")
    # Demo illumination is a display simulation, never applied to recorded data.
    if demo_scale != 1.0:
        image = np.clip(image.astype(np.float32) * demo_scale, 0, 255).astype(np.uint8)
    height, width = image.shape[:2]
    gray = cv2.cvtColor(image[height // 4:3 * height // 4, width // 4:3 * width // 4], cv2.COLOR_BGR2GRAY)
    scale = min(800 / width, 600 / height, 1.0)
    preview = cv2.resize(image, (max(1, round(width * scale)), max(1, round(height * scale))),
                         interpolation=cv2.INTER_AREA) if scale < 1 else image
    overlay_result = None
    if overlay:
        # Metering above always uses the original image, including during Auto Tune.
        overlay_result = dict(status=overlay["status"], points=0, calibration=overlay["projector"].label)
        if overlay.get("cloud") is not None:
            try:
                from sensor_msgs.msg import PointCloud2
                if (width, height) != (overlay["projector"].width, overlay["projector"].height):
                    raise ValueError("Overlay image resolution does not match its calibration")
                cloud = deserialize_message(overlay["cloud"], PointCloud2)
                rendered = preview.copy()
                overlay_result["points"] = overlay["projector"].draw(rendered, cloud, overlay["near"], overlay["far"], message.header.frame_id)
                preview = rendered
            except Exception as error:
                overlay_result["status"] = "Overlay unavailable: " + str(error)
    ok, encoded = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise RuntimeError("Cannot encode the camera preview")
    return dict(jpeg=encoded.tobytes(), width=message.width, height=message.height, overlay=overlay_result,
                brightness=float(gray.mean()), highlights_percent=float((gray >= 250).mean() * 100),
                shadows_percent=float((gray <= 10).mean() * 100))
