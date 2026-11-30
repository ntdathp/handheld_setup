"""Recorder telemetry and between-take camera exposure control."""
import math
import os
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Optional


MIN_TUNE_EXPOSURE_US = 100.0
MAX_TUNE_EXPOSURE_US = 10000.0
MAX_TUNE_GAIN_DB = 30.0


@dataclass(frozen=True)
class FieldBagRun:
    path: Path
    started: float
    stopped: Optional[float] = None


class FieldState:
    """The recorder thread publishes immutable bag snapshots for the GUI thread."""
    def __init__(self):
        self.bag = None
        self.record_pending = False
        self.tune_enabled = True
        self.tuning_supported = True
        self.retry = 0
        self.camera_status = "Waiting for camera"
        self.camera_values = None

    def opened(self, path):
        self.bag = FieldBagRun(Path(path), time.monotonic())

    def closed(self, when, path):
        if self.bag and self.bag.stopped is None:
            self.bag = replace(self.bag, stopped=when, path=Path(path))


def bag_directory_size(path):
    """Count logical bytes of all regular files, including split bags and journals."""
    total = 0
    directories = [path]
    while directories:
        with os.scandir(directories.pop()) as entries:
            for entry in entries:
                try:
                    if entry.is_dir(follow_symlinks=False):
                        directories.append(entry.path)
                    elif entry.is_file(follow_symlinks=False):
                        total += entry.stat(follow_symlinks=False).st_size
                except FileNotFoundError:
                    # SQLite journals or temporary metadata may disappear during a scan.
                    continue
    return total


def field_duration(seconds):
    hours, rest = divmod(max(0, int(seconds)), 3600)
    minutes, seconds = divmod(rest, 60)
    return f"{hours:02d}:{minutes:02d}:{seconds:02d}"


def field_size(size):
    for unit in ("B", "KiB", "MiB", "GiB", "TiB"):
        if size < 1024 or unit == "TiB":
            return f"{size:.0f} B" if unit == "B" else f"{size:.1f} {unit}"
        size /= 1024


def frame_light(image):
    """Meter the central image on a sparse grid, retaining all four Bayer phases."""
    import numpy as np

    enc = image.encoding.lower()
    bayer = enc.startswith("bayer_")
    if enc.startswith(("rgb", "bgr")):
        channels = 4 if enc.startswith(("rgba", "bgra")) else 3
    elif bayer or enc in ("mono8", "mono16", "8uc1", "16uc1"):
        channels = 1
    else:
        raise ValueError(f"unsupported image encoding {image.encoding}")
    is16 = enc.endswith("16") or enc == "16uc1"
    dtype = np.dtype((">u2" if image.is_bigendian else "<u2") if is16 else "u1")
    h, w = image.height, image.width
    if h < 2 or w < 2 or image.step < w * channels * dtype.itemsize:
        raise ValueError("invalid image dimensions or stride")
    pixels = np.ndarray((h, w, channels), dtype=dtype, buffer=memoryview(image.data),
                        strides=(image.step, channels * dtype.itemsize, dtype.itemsize))
    ys = np.linspace(h // 8, min(h - 2, h * 7 // 8), min(h - 1, 32), dtype=int)
    xs = np.linspace(w // 8, min(w - 2, w * 7 // 8), min(w - 1, 48), dtype=int)
    # Only the sampled pixels are converted to floats, even for full-resolution frames.
    samples = pixels[ys[:, None], xs].astype(np.float32)
    if bayer:
        for dy, dx in ((0, 1), (1, 0), (1, 1)):
            samples += pixels[ys[:, None] + dy, xs + dx]
        samples *= .25
    if channels > 1:
        weights = (.299, .587, .114) if enc.startswith("rgb") else (.114, .587, .299)
        samples = samples[:, :, :3] @ weights
    if is16:
        samples /= 257.0
    return float(np.mean(np.clip(samples, 8, 247))), float(np.mean(samples >= 249))


def tune_exposure(exposure_us, gain_db, light, clipped):
    """Adapt from daylight to low light within the rig's 10 Hz exposure budget."""
    if (not all(math.isfinite(value) for value in (exposure_us, gain_db, light, clipped))
            or exposure_us <= 0 or gain_db < 0 or light < 0 or not 0 <= clipped <= 1):
        raise ValueError("Invalid camera exposure, gain or brightness")
    if (90 <= light <= 140 and clipped < .12
            and MIN_TUNE_EXPOSURE_US <= exposure_us <= MAX_TUNE_EXPOSURE_US
            and gain_db <= MAX_TUNE_GAIN_DB):
        return None
    factor = max(.5, min(2.5, (112 / max(1, light)) ** .8))
    if clipped >= .12:
        factor = min(factor, .7)
    effective = exposure_us * 10 ** (gain_db / 20) * factor
    exposure = round(max(MIN_TUNE_EXPOSURE_US, min(MAX_TUNE_EXPOSURE_US, effective)) / 10) * 10.0
    gain = round(max(0.0, min(MAX_TUNE_GAIN_DB, 20 * math.log10(max(1, effective / exposure)))), 1)
    return exposure, gain


def camera_parameter_names(workspace):
    """Use the feature names mapped by the triggered camera's GenICam definition."""
    names = {"ExposureTime": "exposure_time", "Gain": "gain"}
    path = Path(workspace) / "gui" / "blackfly_s_triggered.yaml"
    if path.is_file():
        import yaml
        pending = [yaml.safe_load(path.read_text())]
        while pending:
            item = pending.pop()
            if isinstance(item, list):
                pending.extend(item)
            elif isinstance(item, dict):
                node = str(item.get("node", "")).rsplit("/", 1)[-1]
                if node in names and isinstance(item.get("name"), str):
                    names[node] = item["name"]
                pending.extend(item.values())
    return names["ExposureTime"], names["Gain"]


class FieldEngineMonitor:
    """Hooks run on the capture worker that owns the writer and the ROS executor."""
    def __init__(self, engine, state):
        self.engine = engine
        self.state = state
        self.writer = None
        self.session = None
        self.client = None
        self.names = None
        self.future = None
        self.proposed = None
        self.settle_frames = 0
        self.next_sample = 0.0
        self.suspend = False
        self.problem = None
        self.last_retry = state.retry
        # Attach before the factory returns the engine to the window or starts its worker.
        self.receive = getattr(engine, "_receive", None)
        start_name = next((name for name in ("_start_recording", "_record_bag", "_start_bag", "_record")
                           if callable(getattr(engine, name, None))), None)
        poll_name = "_poll_camera_update" if callable(getattr(engine, "_poll_camera_update", None)) else "_poll_process"
        self.stop = getattr(engine, "_stop_recording", None)
        self.poll = getattr(engine, poll_name)
        self.state.tuning_supported = start_name is not None and callable(self.receive)
        if self.state.tuning_supported:
            self.start = getattr(engine, start_name)
            engine._receive = self.on_receive
            setattr(engine, start_name, self.start_bag)
        if callable(self.stop):
            engine._stop_recording = self.stop_bag
        setattr(engine, poll_name, self.on_poll)

    def sync_writer(self, stopped=None):
        writer = self.engine.writer
        if writer is self.writer:
            return
        if self.writer is not None:
            self.state.closed(time.monotonic() if stopped is None else stopped, self.writer.path)
        self.writer = writer
        if writer is not None:
            self.state.opened(writer.path)

    def on_poll(self, *args, **kwargs):
        result = self.poll(*args, **kwargs)
        self.sync_writer()
        self.check_session()
        if self.last_retry != self.state.retry:
            self.last_retry = self.state.retry
            self.problem = None
        self.finish_adjustment()
        return result

    def check_session(self):
        node = getattr(self.engine, "node", None)
        process = getattr(self.engine, "process", None)
        key = (node, process, getattr(self.engine, "generator", None))
        if key == self.session:
            return
        if self.client is not None:
            try:
                self.session[0].destroy_client(self.client)
            except (RuntimeError, AttributeError):
                pass  # The original engine may have already destroyed its node.
        self.session = key
        self.client = self.future = self.names = self.proposed = self.problem = None
        self.settle_frames = 0
        self.next_sample = 0.0
        self.state.camera_values = None
        self.state.camera_status = "Waiting for camera"

    def finish_adjustment(self):
        if self.future is None or not self.future.done():
            return
        future, self.future = self.future, None
        try:
            reply = future.result().result
            if not reply.successful:
                raise ValueError(reply.reason or "camera rejected the settings")
        except Exception as exc:
            self.report_problem(str(exc))
            return
        self.engine.config.exposure_us, self.engine.config.gain_db = self.proposed
        self.state.camera_values = self.proposed
        # Allow newly exposed frames through before arming the writer or metering again.
        self.settle_frames = 2
        self.state.camera_status = "Settling"
        self.next_sample = time.monotonic() + .6

    def report_problem(self, detail):
        if self.problem != detail:
            self.engine.log(f"Camera auto-tune unavailable. {detail}")
        self.problem = detail
        self.state.camera_status = f"Tuning unavailable · {detail}"

    def request_adjustment(self, values):
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter

        node = self.session[0]
        if self.client is None:
            self.names = camera_parameter_names(self.engine.config.workspace)
            self.client = node.create_client(SetParametersAtomically, "/camera/set_parameters_atomically")
        if not self.client.service_is_ready():
            self.state.camera_status = "Waiting for camera controls"
            return
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter(name, value=float(value)).to_parameter_msg()
                              for name, value in zip(self.names, values)]
        self.proposed = values
        self.future = self.client.call_async(request)
        self.state.camera_status = "Adjusting"

    def on_receive(self, topic, payload, *args, **kwargs):
        result = self.receive(topic, payload, *args, **kwargs)
        if topic != "/camera/image_raw" or self.engine.writer is not None:
            return result
        self.check_session()
        if self.settle_frames:
            self.settle_frames -= 1
            return result
        now = time.monotonic()
        demo = bool(getattr(self.engine, "demo", False))
        if (not self.state.tune_enabled or self.suspend or self.future is not None
                or self.problem or now < self.next_sample or getattr(self.engine, "mode", "") == "camera"
                or (not demo and (self.session[0] is None or self.session[1] is None))):
            return result
        self.next_sample = now + .8
        try:
            cfg = self.engine.config
            current = float(cfg.exposure_us), float(cfg.gain_db)
            self.state.camera_values = current
            if isinstance(payload, (bytes, memoryview, bytearray)):
                from rclpy.serialization import deserialize_message
                from sensor_msgs.msg import Image
                payload = deserialize_message(bytes(payload), Image)
            try:
                light, clipped = frame_light(payload)
            except (ValueError, TypeError, BufferError) as exc:
                # Skip a short or unsupported frame. A later valid frame can still be metered.
                self.state.camera_status = f"Waiting for a usable frame · {exc}"
                return result
            if demo:
                light = min(255, light * current[0] / 2000 * 10 ** (current[1] / 20))
            values = tune_exposure(*current, light, clipped)
            if values is None:
                self.state.camera_status = "Exposure ready"
            elif current == values:
                self.state.camera_status = ("Low light limit · add light" if light < 90
                                            else "Exposure limit reached")
            elif demo:
                cfg.exposure_us, cfg.gain_db = values
                self.state.camera_values = values
                self.state.camera_status = "Adjusting (demo)"
            else:
                self.request_adjustment(values)
        except Exception as exc:
            self.report_problem(str(exc))
        return result

    def start_bag(self, *args, **kwargs):
        if self.suspend or self.engine.writer is not None:
            return
        self.state.record_pending = True
        self.suspend = True
        try:
            # Keep processing frames and the outstanding parameter reply on the owning
            # executor. No new changes may be sent after the record request.
            deadline = time.monotonic() + 2.0
            self.check_session()
            self.finish_adjustment()
            while self.future is not None or self.settle_frames:
                if time.monotonic() >= deadline or self.engine.executor is None:
                    self.engine.log("Waiting for the camera adjustment. Press F9 again to start recording.")
                    return
                if getattr(self.engine, "ros_thread", None) is not None:
                    # DDS is owned by the dedicated receiver; process its inbox
                    # here so tuning can settle without concurrent executor spins.
                    self.engine._drain_ingress()
                    time.sleep(.001)
                else:
                    self.engine.executor.spin_once(timeout_sec=.015)
                self.finish_adjustment()
            result = self.start(*args, **kwargs)
            self.sync_writer()
            return result
        finally:
            self.suspend = False
            self.state.record_pending = False

    def stop_bag(self, *args, **kwargs):
        ended = time.monotonic()
        self.sync_writer()
        previous = self.suspend
        self.suspend = True
        try:
            return self.stop(*args, **kwargs)
        finally:
            self.sync_writer(stopped=ended)
            self.suspend = previous
