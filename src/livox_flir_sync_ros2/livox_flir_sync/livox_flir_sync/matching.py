"""Match camera hardware timestamps without shifting on dropped frames."""
from dataclasses import dataclass

@dataclass(frozen=True)
class Trigger:
    index: int
    second: int
    device_us: int
    stamp_ns: int


class CameraMatcher:
    """Use independent camera latch before arming, then timestamp deltas.

    Frame IDs are diagnostic only: they do not necessarily count rejected
    triggers. A missing image therefore cannot shift the whole stream by one.
    """
    def __init__(self, camera_minus_device_ns, tolerance_ns=15_000_000):
        self.offset = camera_minus_device_ns
        self.tolerance = tolerance_ns
        self.last_index = -1
        self.last_camera_ns = -1

    def match(self, camera_start_ns, triggers):
        if camera_start_ns <= self.last_camera_ns:
            raise ValueError('Camera clock reset/non-monotonic timestamp')
        predicted_device_ns = camera_start_ns - self.offset
        candidates = [t for t in triggers if t.index > self.last_index
                      and abs(t.device_us * 1000 - predicted_device_ns) < self.tolerance]
        if len(candidates) != 1:
            return None
        event = candidates[0]
        new_offset = camera_start_ns - event.device_us * 1000
        self.offset += (new_offset - self.offset) // 4
        self.last_index = event.index
        self.last_camera_ns = camera_start_ns
        return event
