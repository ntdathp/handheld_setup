"""Hardware-free operator demo. Synthetic rates and scenes are labelled in the UI."""
import math
import time
import tempfile
from pathlib import Path

from PyQt5 import QtCore, QtGui, QtWidgets

from field_capture_ui import DAY_EXPOSURE_US, DAY_GAIN_DB, FieldView
from field_runtime import FieldState, tune_exposure


def point(x, y):
    return QtCore.QPointF(x, y)


class DemoPreview(QtWidgets.QLabel):
    def __init__(self):
        super().__init__("Start Camera Preview to see live images")
        self.frame = 0
        self.active = False
        self.overlay = True
        self.light = 112.0

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#14202b"))
        if not self.active:
            painter.setPen(QtGui.QColor("#e2e9ed"))
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter, "Press F2 to start sensors")
            return
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.scale(self.width() / 600, self.height() / 360)
        shift = math.sin(self.frame * .025) * 18
        painter.fillRect(0, 0, 600, 168, QtGui.QColor("#c7dbe0"))
        painter.fillRect(0, 168, 600, 192, QtGui.QColor("#9da19b"))
        edges = [((0, 86), (183 + shift, 132)), ((183 + shift, 132), (183 + shift, 204)),
                 ((0, 270), (183 + shift, 204)), ((0, 86), (0, 270)),
                 ((384 + shift, 114), (600, 37)), ((384 + shift, 114), (384 + shift, 211)),
                 ((384 + shift, 211), (600, 311)), ((600, 37), (600, 311)),
                 ((183 + shift, 204), (90 + shift, 360)), ((384 + shift, 211), (515 + shift, 360))]
        painter.setPen(QtCore.Qt.NoPen)
        for corners, color in (([edges[0][0], edges[0][1], edges[1][1], edges[2][0]], "#a78e76"),
                               ([edges[4][0], edges[4][1], edges[6][1], edges[5][1]], "#b7ab9d")):
            painter.setBrush(QtGui.QColor(color))
            painter.drawPolygon(QtGui.QPolygonF([point(*p) for p in corners]))
        painter.setPen(QtGui.QPen(QtGui.QColor("#615e5a"), 1.6))
        for a, b in edges:
            painter.drawLine(point(*a), point(*b))
        if self.light < 112:
            painter.fillRect(0, 0, 600, 360, QtGui.QColor(0, 0, 0, int((112 - self.light) * 1.4)))
        elif self.light > 112:
            painter.fillRect(0, 0, 600, 360, QtGui.QColor(255, 255, 255, int((self.light - 112) * .8)))
        if self.overlay:
            for a, b in edges:
                for i in range(26):
                    t = i / 25
                    x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                    color = QtGui.QColor.fromHsv(int(30 + min(1, abs(x - 300) / 300) * 155), 230, 250)
                    painter.setPen(QtGui.QPen(color, 3.5, cap=QtCore.Qt.RoundCap))
                    painter.drawPoint(point(x, y))


class DemoWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("MID-360S + FLIR · Demo")
        self.resize(1010, 650)
        self.tabs = QtWidgets.QTabWidget()
        self.setCentralWidget(self.tabs)
        capture = QtWidgets.QWidget()
        capture_layout = QtWidgets.QVBoxLayout(capture)
        self.start_btn = QtWidgets.QPushButton("Start Sensors")
        self.stop_btn = QtWidgets.QPushButton("Stop Sensors")
        self.record_btn = QtWidgets.QPushButton("Record Bag")
        self.finish_btn = QtWidgets.QPushButton("Stop Recording")
        for button in [self.start_btn, self.stop_btn, self.record_btn, self.finish_btn]:
            capture_layout.addWidget(button)
        self.state = QtWidgets.QLabel()
        self.state.setStyleSheet("font-weight: bold; font-size: 17px;")
        capture_layout.addWidget(self.state)
        self.rates = QtWidgets.QLabel()
        self.rates.setWordWrap(True)
        capture_layout.addWidget(self.rates)
        note = QtWidgets.QLabel(f"Daylight preset · {DAY_EXPOSURE_US / 1000:g} ms · {DAY_GAIN_DB:g} dB")
        capture_layout.addWidget(note)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        capture_layout.addWidget(self.log, 1)
        self.tabs.addTab(capture, "Capture")
        camera = QtWidgets.QWidget()
        cam_layout = QtWidgets.QVBoxLayout(camera)
        self.preview = DemoPreview()
        self.overlay_check = QtWidgets.QCheckBox("LiDAR Overlay")
        self.overlay_status = QtWidgets.QLabel()
        for widget in [self.preview, self.overlay_check, self.overlay_status]:
            cam_layout.addWidget(widget)
        self.tabs.addTab(camera, "Camera Tuning")
        self.running = self.recording = False
        self.field_state = FieldState()
        self.demo_storage = tempfile.TemporaryDirectory(prefix="mid360s-gui-demo-")
        self.demo_file = None
        self.take_count = 0
        self.exposure_us, self.gain_db = DAY_EXPOSURE_US, DAY_GAIN_DB
        self.start_btn.clicked.connect(self.start_sensors)
        self.stop_btn.clicked.connect(self.stop_sensors)
        self.record_btn.clicked.connect(self.start_bag)
        self.finish_btn.clicked.connect(self.stop_bag)
        self.overlay_check.toggled.connect(self.toggle_overlay)
        self.update_state()
        self.field_view = FieldView(self)
        self.frame_timer = QtCore.QTimer(self)
        self.frame_timer.timeout.connect(self.tick)
        self.frame_timer.start(100)
        self.note("Demo mode uses simulated images, LiDAR points, and sensor rates.")

    def note(self, message):
        self.log.appendPlainText(time.strftime("%H:%M:%S") + "  " + message)

    def confirm_action(self, title, text):
        return QtWidgets.QMessageBox.question(self, title, text) == QtWidgets.QMessageBox.Yes

    def start_sensors(self):
        if self.confirm_action("Start Sensors?", "Start the simulated sensors?"):
            self.running = True
            self.exposure_us, self.gain_db = DAY_EXPOSURE_US, DAY_GAIN_DB
            self.field_state.camera_values = self.exposure_us, self.gain_db
            self.field_state.camera_status = "Metering"
            self.note("Simulated sensors started.")
            self.update_state()

    def stop_sensors(self):
        if self.confirm_action("Stop Sensors?", "Stop the sensors and finish any active recording?"):
            if self.recording:
                self.finalize_demo_bag()
                self.note("Demo recording stopped.")
            self.running = False
            self.note("Sensors stopped.")
            self.update_state()

    def start_bag(self):
        if self.confirm_action("Record Bag?", "Start a demo recording?"):
            self.take_count += 1
            root = Path(self.demo_storage.name) / f"demo_take_{self.take_count:03d}"
            root.mkdir()
            self.demo_file = (root / "frames.demo").open("wb", buffering=0)
            self.field_state.opened(root)
            self.recording = True
            self.note("Demo recording started.")
            self.update_state()

    def stop_bag(self):
        if self.confirm_action("Stop Recording?", "Stop the demo recording and keep the sensors running?"):
            self.finalize_demo_bag()
            self.note("Demo recording stopped. Sensors are still running.")
            self.update_state()

    def finalize_demo_bag(self):
        stopped = time.monotonic()
        path = self.field_state.bag.path
        self.demo_file.close()
        self.demo_file = None
        (path / "summary.txt").write_text("Simulated capture data.\n")
        self.field_state.closed(stopped, path)
        self.recording = False

    def closeEvent(self, event):
        self.frame_timer.stop()
        if self.recording:
            self.finalize_demo_bag()
        self.demo_storage.cleanup()
        super().closeEvent(event)

    def update_state(self):
        self.start_btn.setEnabled(not self.running)
        self.stop_btn.setEnabled(self.running)
        self.record_btn.setEnabled(self.running and not self.recording)
        self.finish_btn.setEnabled(self.recording)
        self.preview.active = self.running
        self.state.setText("Recording (demo)" if self.recording else
                           ("Sensors running" if self.running else "Sensors off"))
        self.rates.setText("LiDAR  10 Hz    ·    Camera  10 Hz    ·    IMU  200 Hz"
                           if self.running else "LiDAR  —    ·    Camera  —    ·    IMU  —")
        self.toggle_overlay(self.overlay_check.isChecked())

    def toggle_overlay(self, checked):
        self.preview.overlay = checked
        self.overlay_status.setText("Simulated points" if checked and self.running else "")
        self.preview.update()

    def tick(self):
        if self.running:
            self.preview.frame += 1
            illumination = 46 + 6 * math.sin(self.preview.frame * .03)
            self.preview.light = min(255., illumination * self.exposure_us / DAY_EXPOSURE_US *
                                     10 ** (self.gain_db / 20))
            if self.recording:
                self.demo_file.write(bytes(2048))
            elif self.field_state.tune_enabled and self.preview.frame % 8 == 1:
                values = tune_exposure(self.exposure_us, self.gain_db, self.preview.light, 0)
                if values is not None:
                    self.exposure_us, self.gain_db = values
                self.field_state.camera_values = self.exposure_us, self.gain_db
                self.field_state.camera_status = "Adjusting" if values else "Exposure ready"
            self.preview.update()
