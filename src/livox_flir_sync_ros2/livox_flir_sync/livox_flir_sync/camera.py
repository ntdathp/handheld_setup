"""Spinnaker hardware-triggered acquisition, adapted from the local Horizon setup."""
import time

class Camera:
    def __init__(self, serial_number, exposure_us, gain_db):
        import PySpin
        self.p = PySpin
        self.system = PySpin.System.GetInstance()
        self.cameras = self.system.GetCameras()
        self.cam = None
        self.started = False
        try:
            if not serial_number:
                raise RuntimeError('Set camera_serial explicitly (from SpinView)')
            self.cam = self.cameras.GetBySerial(serial_number)
            if not self.cam.IsValid():
                raise RuntimeError(f'FLIR {serial_number} not found')
            self.cam.Init()
            self.nm = self.cam.GetNodeMap()
            self.enum('TriggerSelector', 'FrameStart')
            self.enum('TriggerMode', 'Off')
            self.enum('LineSelector', 'Line3')
            self.enum('LineMode', 'Input')
            self.boolean('LineInverter', False)
            self.enum('TriggerSource', 'Line3')
            self.enum('TriggerActivation', 'RisingEdge')
            self.enum('TriggerOverlap', 'Off')
            delay = self.p.CFloatPtr(self.nm.GetNode('TriggerDelay'))
            self.number('TriggerDelay', max(0.0, float(delay.GetMin())))
            self.trigger_delay_us = float(delay.GetValue())
            self.enum('ExposureAuto', 'Off')
            self.enum('ExposureMode', 'Timed')
            self.number('ExposureTime', exposure_us)
            self.enum('GainAuto', 'Off')
            self.number('Gain', gain_db)
            self.boolean('AcquisitionFrameRateEnable', False)
            self.enum('AcquisitionMode', 'Continuous')
            self.enum('PixelFormat', 'BayerRG8')
            # Never silently substitute software trigger or free-running mode.
            self.boolean('ChunkModeActive', True)
            for item in ('Timestamp', 'FrameID', 'ExposureTime'):
                self.enum('ChunkSelector', item)
                self.boolean('ChunkEnable', True)
            stream = self.cam.GetTLStreamNodeMap()
            self.enum('StreamBufferHandlingMode', 'OldestFirst', stream)
            self.enum('TriggerMode', 'On')
        except Exception:
            self.close()
            raise

    def enum(self, key, value, nm=None):
        node = self.p.CEnumerationPtr((nm or self.nm).GetNode(key))
        # Some input-only lines expose LineMode as read-only Input.
        if self.p.IsReadable(node) and node.GetCurrentEntry().GetSymbolic() == value:
            return
        entry = node.GetEntryByName(value)
        if not self.p.IsWritable(node) or not self.p.IsReadable(entry):
            raise RuntimeError(f'FLIR feature unavailable: {key}={value}')
        node.SetIntValue(entry.GetValue())
        if node.GetCurrentEntry().GetSymbolic() != value:
            raise RuntimeError(f'FLIR feature readback failed: {key}')

    def boolean(self, key, value):
        node = self.p.CBooleanPtr(self.nm.GetNode(key))
        if self.p.IsReadable(node) and node.GetValue() == value:
            return
        if not self.p.IsWritable(node):
            raise RuntimeError(f'FLIR feature not writable: {key}')
        node.SetValue(value)

    def number(self, key, value):
        node = self.p.CFloatPtr(self.nm.GetNode(key))
        if self.p.IsReadable(node) and abs(node.GetValue() - value) < 1e-6:
            return
        if not self.p.IsWritable(node) or not node.GetMin() <= value <= node.GetMax():
            raise RuntimeError(f'FLIR {key} cannot be set to {value}')
        node.SetValue(value)

    def latch(self):
        command = self.p.CCommandPtr(self.nm.GetNode('TimestampLatch'))
        value = self.p.CIntegerPtr(self.nm.GetNode('Timestamp'))
        if not self.p.IsWritable(command):
            raise RuntimeError('Camera TimestampLatch is not writable')
        samples = []
        for _ in range(12):
            before = time.monotonic_ns()
            command.Execute()
            if not self.p.IsReadable(value):
                raise RuntimeError('Camera Timestamp is not readable after latch')
            # Firmware 1605.1.3.0: Timestamp already reports nanoseconds.
            latched = int(value.GetValue())
            after = time.monotonic_ns()
            samples.append((after - before, (before + after) // 2, latched))
        return min(samples)

    def begin(self):
        self.cam.BeginAcquisition()
        self.started = True

    def close(self):
        if self.cam is not None:
            try:
                if self.started:
                    self.cam.EndAcquisition()
                if self.cam.IsInitialized():
                    self.cam.DeInit()
            finally:
                self.cam = None
        if hasattr(self, 'cameras'):
            self.cameras.Clear()
        if hasattr(self, 'system'):
            self.system.ReleaseInstance()
            del self.system


