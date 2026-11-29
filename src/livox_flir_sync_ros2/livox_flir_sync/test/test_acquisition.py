"""Exercise actual ROS Image creation with simulated camera/clock hardware."""
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('livox_ros_driver2.msg')
from livox_flir_sync.acquisition import Acquisition
from livox_flir_sync.matching import CameraMatcher


class Publisher:
    def __init__(self, node, topic):
        self.node, self.topic = node, topic

    def publish(self, msg):
        self.node.messages.setdefault(self.topic, []).append(msg)
        if self.topic == 'sync/frame_metadata' and len(self.node.messages[self.topic]) == 2:
            self.node.stop.set()


class FakeNode:
    def __init__(self):
        self.stop = threading.Event()
        self.messages = {}

    def declare_parameter(self, name, default):
        return SimpleNamespace(value='25465415' if name == 'camera_serial' else default)

    def create_publisher(self, msg_type, topic, qos):
        return Publisher(self, topic)

    def create_subscription(self, *args):
        return None

    def get_logger(self):
        return Mock()


class FakeImage:
    def __init__(self, index):
        self.index = index
        self.released = False

    def IsIncomplete(self): return False
    def GetTimeStamp(self): return 5000000000 + self.index * 100000000 + 10040000
    def GetFrameID(self): return self.index + 100
    def GetChunkData(self): return SimpleNamespace(GetExposureTime=lambda: 10000.0)
    def GetHeight(self): return 2
    def GetWidth(self): return 3
    def GetNDArray(self): return SimpleNamespace(tobytes=lambda order: bytes(range(6)))
    def Release(self): self.released = True


def test_real_image_headers_follow_matching_trigger_despite_dropped_frame():
    rclpy.init()
    try:
        node = FakeNode()
        capture = Acquisition(node, node.stop)
        images = [FakeImage(0), FakeImage(2)]
        camera_images = iter(images)
        capture.camera = SimpleNamespace(trigger_delay_us=40.0,
            cam=SimpleNamespace(GetNextImage=lambda timeout: next(camera_images)),
            p=SimpleNamespace(SpinnakerException=RuntimeError))
        epoch_ns = 1794270000000000000
        for index in range(3):
            capture.event(['T', 7, index + 20, 2, 1000000 + index * 100000,
                           epoch_ns + index * 100000000])
        capture.lidar_ns, capture.lidar_received = epoch_ns, time.monotonic_ns()
        capture.capture(CameraMatcher(4000000000))
        assert capture.failure is None
        result = node.messages['camera/image_raw']
        stamps = [msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec for msg in result]
        assert stamps == [epoch_ns + 40000, epoch_ns + 200040000]
        assert result[0].encoding == 'bayer_rggb8'
        assert len(result[0].data) == 6
        assert all(image.released for image in images)
        assert len(node.messages['camera/camera_info']) == 2
    finally:
        rclpy.shutdown()
