"""Own the protocol-v2 clock independently of ROS/image processing and Qt."""
import collections
import importlib.util
import queue
from pathlib import Path
import threading
import time


def load_protocol():
    path = (Path(__file__).resolve().parent.parent / 'src/livox_flir_sync_ros2/'
            'livox_flir_sync/livox_flir_sync/protocol.py')
    spec = importlib.util.spec_from_file_location('mid360_gui_clock_protocol', path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'ESP32 protocol module is missing: {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def camera_trigger_ready(text):
    """The driver logs checked feature writes before reporting acquisition ready."""
    if 'camera driver node started up!' not in text:
        return False
    failures = ('failed:', 'instead of:', 'Spinnaker:', 'Exception', '[ERROR]')
    if any(word in text for word in failures):
        raise RuntimeError('Camera trigger configuration failed; see the driver log')
    required = (
        'AcquisitionControl/TriggerSelector to: FrameStart',
        'DigitalIOControl/LineSelector to: Line3',
        'DigitalIOControl/LineMode to: Input',
        'AcquisitionControl/TriggerSource to: Line3',
        'AcquisitionControl/TriggerActivation to: RisingEdge',
        'AcquisitionControl/TriggerMode to: On',
        'AcquisitionControl/AcquisitionFrameRateEnable to: 0',
    )
    if not all(feature in text for feature in required):
        raise RuntimeError('Camera did not confirm the required Line3 trigger configuration')
    return True


class ESP32Clock(threading.Thread):
    def __init__(self, port, directory, serial_factory=None):
        super().__init__(name='esp32-clock', daemon=False)
        self.port = port
        self.csv_path = Path(directory) / 'esp32_events.csv'
        self.serial_factory = serial_factory
        self.stop_requested = threading.Event()
        self.camera_ready = threading.Event()
        self.messages = queue.Queue(maxsize=512)
        self.lock = threading.Lock()
        self.values = dict(state='connecting', port=port, error='', session=None,
                           epoch_seconds=None, pps_count=0, trigger_count=0,
                           heartbeat_count=0, stop_acknowledged=False,
                           csv=str(self.csv_path), gps_lock_verified=False)
        self.times = {'P': collections.deque(maxlen=8), 'T': collections.deque(maxlen=50)}
        self.last_event = self.last_heartbeat = None

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            values = dict(self.values)
            values['healthy'] = (values['state'] == 'running' and not values['error']
                                 and self.last_event is not None and now - self.last_event < 1.5
                                 and values['pps_count'] >= 1 and values['trigger_count'] >= 2)
            values['heartbeat_age'] = None if self.last_heartbeat is None else now - self.last_heartbeat
            for kind, name in (('P', 'pps_hz'), ('T', 'trigger_hz')):
                times = self.times[kind]
                values[name] = ((len(times) - 1) * 1e6 / (times[-1] - times[0])
                                if len(times) > 1 and times[-1] > times[0] else 0.)
        return values

    def _enqueue(self, value):
        try:
            self.messages.put_nowait(value)
        except queue.Full:
            raise RuntimeError('ESP32 event queue overflow; stopping pulses')

    def _status(self, **values):
        with self.lock:
            self.values.update(values)
        self._enqueue(('status', self.snapshot()))

    def _event(self, row, received):
        kind = row[0]
        with self.lock:
            self.times[kind].append(row[4])
            self.values['pps_count' if kind == 'P' else 'trigger_count'] += 1
            self.last_event = time.monotonic()
            became_running = self.values['state'] == 'armed'
            if became_running:
                self.values['state'] = 'running'
        self._enqueue(('event', row, received))
        if became_running:
            self._enqueue(('status', self.snapshot()))

    def _before_arm(self, offset, rtt):
        self._status(state='waiting_for_camera', best_q_rtt_us=rtt)
        deadline = time.monotonic() + 40
        while not self.camera_ready.wait(.05):
            if self.stop_requested.is_set():
                return
            if time.monotonic() > deadline:
                raise RuntimeError('Camera was not ready for external triggers; ESP32 was not armed')

    def run(self):
        try:
            protocol = load_protocol()
        except Exception as exc:
            self._status(state='error', error=str(exc))
            return
        owner = self

        class ClockLink(protocol.Link):
            def send(self, payload):
                super().send(payload)
                if payload.startswith('K,'):
                    with owner.lock:
                        owner.values['heartbeat_count'] += 1
                        owner.last_heartbeat = time.monotonic()
                    owner._enqueue(('status', owner.snapshot()))

        try:
            if self.serial_factory is None:
                import serial
                factory = serial.Serial
            else:
                factory = self.serial_factory
            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            with factory(self.port, 115200, timeout=.05, write_timeout=.5, exclusive=True) as port:
                link = ClockLink(port)
                try:
                    with self.csv_path.open('x', newline='') as output:
                        protocol.run(link, output, on_event=self._event,
                                     on_status=lambda values: self._status(**values),
                                     should_stop=self.stop_requested.is_set, before_arm=self._before_arm)
                finally:
                    # A stop request is checked between UART reads, not on the Qt thread.
                    try:
                        protocol.stop_clock(link)
                        with self.lock:
                            self.values['stop_acknowledged'] = True
                    except Exception as exc:
                        with self.lock:
                            self.values['error'] = f'Stop acknowledgement missing: {exc}'
        except Exception as exc:
            with self.lock:
                self.values['error'] = str(exc)
        finally:
            with self.lock:
                self.values['state'] = 'error' if self.values['error'] else 'stopped'
            # Cleanup must finish even if the ROS-side event queue is full.
            try:
                self._enqueue(('status', self.snapshot()))
            except RuntimeError:
                pass

    def stop(self):
        self.stop_requested.set()
        self.camera_ready.set()
        self.join(timeout=4.)
        if self.is_alive():
            with self.lock:
                self.values['error'] = 'ESP32 worker did not stop; heartbeat watchdog is the fallback'
            return False
        return self.snapshot()['stop_acknowledged']
