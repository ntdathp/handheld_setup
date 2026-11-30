#!/usr/bin/env python3
"""Touch-friendly English control panel for MID360S + FLIR capture."""
import argparse
import dataclasses
import datetime
import json
import os
from pathlib import Path
import signal
import sys

from PyQt5 import QtCore, QtGui, QtWidgets

from sensor_capture_core import CaptureConfig, CaptureEngine, RATE_TOPICS


UQ_COLOURS = {"purple": "#51247A", "light_purple": "#962A8B"}

STYLE = """
QWidget {font-family:'DejaVu Sans',sans-serif; font-size:14px; color:#2D2338;}
QMainWindow, QWidget#page, QWidget#settingsPage {background:#F7F5FA;}
QFrame#header {background:qlineargradient(x1:0,y1:0,x2:1,y2:0,
  stop:0 #51247A,stop:0.68 #51247A,stop:1 #962A8B); border:0; border-radius:11px;}
QLabel#title {font-size:25px; font-weight:700; color:white; background:transparent;}
QLabel#subtitle {color:#E5D8EF; font-size:12px; background:transparent;}
QLabel#state {background:#F1E8F8; color:#51247A; border:1px solid #DCC8EA;
  border-radius:8px; padding:9px 18px; font-weight:700;}
QLabel#demo {background:#FFF4D6; color:#76530E; border:1px solid #E8D3A2;
  border-radius:7px; padding:7px 10px; font-weight:600;}
QFrame#rateCard {background:white; border:1px solid #E3DBEB;
  border-top:3px solid #51247A; border-radius:10px;}
QLabel#rateName {font-size:14px; font-weight:700; color:#685176;}
QLabel#rateValue {font-size:35px; font-weight:700; color:#51247A;}
QLabel#rateTopic {font-size:10px; color:#776C82;}
QPushButton {min-height:48px; border-radius:8px; padding:5px 16px; font-size:17px;
  font-weight:600; border:1px solid #CDBADB; background:white; color:#51247A;}
QPushButton#start {background:#51247A; border-color:#51247A; color:white;}
QPushButton#record {background:#962A8B; border-color:#962A8B; color:white;}
QPushButton#stop {background:#FFF9FA; color:#9B2442; border-color:#DEC0C9;}
QPushButton#delete {background:#FFF7E9; color:#85571C; border-color:#DDC49F;}
QPushButton:hover:enabled, QPushButton:focus:enabled {border:2px solid #B589CB;}
QPushButton#start:hover:enabled {background:#63358D; border-color:#63358D;}
QPushButton#record:hover:enabled {background:#A83C9D; border-color:#A83C9D;}
QPushButton:disabled, QPushButton#start:disabled, QPushButton#record:disabled,
QPushButton#stop:disabled, QPushButton#delete:disabled {
  background:#ECE7F1; color:#96899F; border:1px solid #E0D7E9;}
QTabWidget::pane {border:0;}
QTabBar::tab {background:#EDE6F3; color:#74617F; min-height:35px;
  min-width:135px; padding:4px 15px; border-bottom:3px solid transparent;}
QTabBar::tab:selected {background:white; color:#51247A; font-weight:700;
  border-bottom:3px solid #51247A;}
QPlainTextEdit {background:#281A36; color:#F0E7F6; border:1px solid #412B53;
  border-radius:8px; font-size:11px; selection-background-color:#962A8B;}
QLineEdit, QDoubleSpinBox {background:white; color:#352440; border:1px solid #D7C9E2;
  border-radius:6px; min-height:35px; padding:4px 8px; font-size:15px;
  selection-background-color:#51247A; selection-color:white;}
QLineEdit:focus, QDoubleSpinBox:focus {border:2px solid #962A8B;}
QLineEdit:disabled, QDoubleSpinBox:disabled {background:#F1EDF5; color:#94869D;}
QGroupBox {background:white; border:1px solid #DFD3E8; border-radius:9px;
  margin-top:18px; padding:16px 14px 12px; font-weight:700; color:#51247A;}
QGroupBox::title {subcontrol-origin:margin; left:14px; padding:0 6px;}
QScrollArea {border:0; background:transparent;}
QLabel#session {background:white; border:1px solid #E0D5E9;
  border-left:4px solid #962A8B; border-radius:7px; padding:9px 14px;}
QLabel#path {font-size:11px; color:#786781;}
QStatusBar {background:#F7F5FA; color:#786781; font-size:11px;}
QMessageBox {background:#F7F5FA;}
QToolTip {background:#51247A; color:white; border:1px solid #962A8B; padding:5px;}
QLabel#cameraPreview {background:#21162B; color:#CFBDDC; border:1px solid #4C355E;
  border-radius:10px; font-size:15px; padding:4px;}
QLabel#cameraReadback {color:#51247A; font-weight:600; font-size:12px;}
QSlider::groove:horizontal {height:9px; background:#E3D9EB; border-radius:4px;}
QSlider::sub-page:horizontal {background:#962A8B; border-radius:4px;}
QSlider::handle:horizontal {background:#51247A; border:2px solid white;
  width:25px; margin:-10px 0; border-radius:13px;}
QSlider:disabled {color:#9C8EA5;}
QCheckBox::indicator {width:22px; height:22px;}
"""


class Bridge(QtCore.QObject):
    event = QtCore.pyqtSignal(str, object)


class RateCard(QtWidgets.QFrame):
    def __init__(self, name, topic):
        super().__init__()
        self.setObjectName("rateCard")
        box = QtWidgets.QVBoxLayout(self)
        box.setContentsMargins(16, 9, 16, 10)
        box.setSpacing(0)
        title = QtWidgets.QLabel(name)
        title.setObjectName("rateName")
        self.value = QtWidgets.QLabel("0.0 Hz")
        self.value.setObjectName("rateValue")
        self.status = QtWidgets.QLabel("No data")
        self.status.setStyleSheet("color:#82718D; font-size:11px")
        topic_label = QtWidgets.QLabel(topic)
        topic_label.setObjectName("rateTopic")
        for widget in (title, self.value, self.status, topic_label):
            box.addWidget(widget)

    def update_rate(self, rate, state):
        self.value.setText(f"{rate.get('hz', 0):.1f} Hz")
        live = rate.get("fresh", False)
        count = rate.get("count", 0)
        text = f"Live · {count:,} received" if live else "Waiting for data" if state == "starting" else "Stream stopped" if count else "No data"
        self.status.setText(text)
        self.status.setStyleSheet(f"font-size:11px; color:{'#247348' if live else '#8A6122' if count else '#82718D'}")


class CameraPreview(QtWidgets.QLabel):
    def __init__(self):
        super().__init__("Start Camera Preview to see live images")
        self.setObjectName("cameraPreview")
        self.setAlignment(QtCore.Qt.AlignCenter)
        self.setMinimumSize(280, 140)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Expanding)
        self.frame = None

    def set_frame(self, jpeg):
        frame = QtGui.QPixmap()
        if frame.loadFromData(jpeg, "JPG"):
            self.frame = frame
            self._fit_frame()

    def clear_frame(self):
        self.frame = None
        self.clear()
        self.setText("Camera preview stopped")

    def _fit_frame(self):
        if self.frame is not None:
            self.setPixmap(self.frame.scaled(self.contentsRect().size() - QtCore.QSize(8, 8),
                                            QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._fit_frame()


class DistanceLegend(QtWidgets.QWidget):
    def __init__(self, near=.5, far=10.):
        super().__init__()
        from lidar_overlay import range_palette_rgb
        palette = range_palette_rgb()
        self.gradient = QtGui.QImage(palette.tobytes(), 1, 256, 3, QtGui.QImage.Format_RGB888).copy()
        self.near, self.far = near, far
        self.setFixedWidth(88)
        self.setMinimumHeight(140)
        self.setToolTip("Distance from the LiDAR origin in metres. Only points within Near/Far are displayed.")

    def set_range(self, near, far):
        self.near, self.far = near, far
        self.update()

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.setPen(QtGui.QColor("#51247A"))
        font = painter.font()
        font.setPixelSize(11)
        painter.setFont(font)
        painter.drawText(QtCore.QRect(0, 0, self.width(), 25), QtCore.Qt.AlignCenter, "Range (m)")
        bar = QtCore.QRect(8, 31, 18, max(60, self.height() - 45))
        painter.drawImage(bar, self.gradient)
        for index in range(5):
            fraction = index / 4
            y = round(bar.top() + fraction * (bar.height() - 1))
            value = self.near + fraction * (self.far - self.near)
            painter.drawLine(27, y, 33, y)
            painter.drawText(37, y + 4, f"{value:.1f}")


class CaptureWindow(QtWidgets.QMainWindow):
    def __init__(self, workspace, settings_file, demo=False, engine_factory=CaptureEngine):
        super().__init__()
        self.setWindowTitle("MID360S + FLIR — Sensor Capture" + (" [DEMO]" if demo else ""))
        self.resize(1120, 760)
        self.setMinimumSize(900, 560)
        self.settings_file = Path(settings_file)
        self.demo = demo
        self.closing = False
        self.shutdown_complete = False
        self.close_confirmed = False
        self.camera_apply_pending = False
        self.auto_tune_requested = False
        self.overlay_timer = QtCore.QTimer(self)
        self.overlay_timer.setSingleShot(True)
        self.overlay_timer.setInterval(200)
        self.overlay_timer.timeout.connect(self.apply_overlay_settings)
        self.last_snapshot = dict(state="stopped", recording="idle", ready=False, rates={})
        defaults = dataclasses.asdict(CaptureConfig(workspace=str(workspace)).normalized())
        if self.settings_file.is_file():
            try:
                defaults.update({k: v for k, v in json.loads(self.settings_file.read_text()).items() if k in defaults})
            except (OSError, ValueError):
                pass
        defaults["workspace"] = str(workspace)
        self.bridge = Bridge()
        self.bridge.event.connect(self.on_event)
        self.engine = engine_factory(self.bridge.event.emit, demo=demo)
        self.build_ui(defaults)
        self.engine.start()
        self.engine.submit("select_output", self.output_edit.text())
        self.signal_timer = QtCore.QTimer(self)
        self.signal_timer.timeout.connect(lambda: None)
        self.signal_timer.start(200)
        self.apply_snapshot(self.last_snapshot)
        self.log("Ready. Open Settings to check the workspace, network and recording folder.")
        if demo:
            self.log("DEMO MODE: synthetic data only. Demo bags are named demo_*. Camera images are 320 × 240.")

    def build_ui(self, config):
        page = QtWidgets.QWidget()
        page.setObjectName("page")
        self.setCentralWidget(page)
        main = QtWidgets.QVBoxLayout(page)
        main.setContentsMargins(18, 12, 18, 12)
        main.setSpacing(8)
        header_panel = QtWidgets.QFrame()
        header_panel.setObjectName("header")
        header = QtWidgets.QHBoxLayout(header_panel)
        header.setContentsMargins(18, 10, 18, 10)
        titles = QtWidgets.QVBoxLayout()
        titles.setSpacing(0)
        title = QtWidgets.QLabel("MID360S + FLIR")
        title.setObjectName("title")
        subtitle = QtWidgets.QLabel("Sensor control · Received Hz · ROS 2 bag recording")
        subtitle.setObjectName("subtitle")
        titles.addWidget(title)
        titles.addWidget(subtitle)
        header.addLayout(titles)
        header.addStretch()
        self.state_label = QtWidgets.QLabel("STOPPED")
        self.state_label.setObjectName("state")
        header.addWidget(self.state_label)
        main.addWidget(header_panel)
        if self.demo:
            banner = QtWidgets.QLabel("DEMO MODE — Simulated sensors. No connected hardware is accessed.")
            banner.setObjectName("demo")
            main.addWidget(banner)
        self.tabs = QtWidgets.QTabWidget()
        main.addWidget(self.tabs, 1)
        capture_page = QtWidgets.QWidget()
        capture = QtWidgets.QVBoxLayout(capture_page)
        capture.setContentsMargins(0, 10, 0, 0)
        capture.setSpacing(8)
        cards = QtWidgets.QHBoxLayout()
        self.cards = {}
        for name, topic in zip(("LIDAR", "CAMERA", "IMU"), RATE_TOPICS):
            card = RateCard(name, topic)
            self.cards[topic] = card
            cards.addWidget(card)
        capture.addLayout(cards)
        self.sync_label = QtWidgets.QLabel("ESP32 sync is off. Start Sensors to arm the clock.")
        self.sync_label.setWordWrap(True)
        self.sync_label.setStyleSheet("color:#51247A; font-size:12px")
        capture.addWidget(self.sync_label)
        sensors = QtWidgets.QHBoxLayout()
        self.start_button = QtWidgets.QPushButton("Start Sensors")
        self.start_button.setObjectName("start")
        self.stop_button = QtWidgets.QPushButton("Stop Sensors")
        self.stop_button.setObjectName("stop")
        self.start_button.clicked.connect(self.start_sensors)
        self.stop_button.clicked.connect(self.stop_sensors)
        sensors.addWidget(self.start_button)
        sensors.addWidget(self.stop_button)
        capture.addLayout(sensors)
        recording = QtWidgets.QHBoxLayout()
        self.record_button = QtWidgets.QPushButton("Record Bag")
        self.record_button.setObjectName("record")
        self.stop_record_button = QtWidgets.QPushButton("Stop Recording")
        self.stop_record_button.setObjectName("stop")
        self.delete_button = QtWidgets.QPushButton("Delete Last Bag")
        self.delete_button.setObjectName("delete")
        self.record_button.clicked.connect(self.start_recording)
        self.stop_record_button.clicked.connect(self.stop_recording)
        self.delete_button.clicked.connect(self.delete_last_bag)
        recording.addWidget(self.record_button)
        recording.addWidget(self.stop_record_button)
        recording.addWidget(self.delete_button)
        capture.addLayout(recording)
        self.session_label = QtWidgets.QLabel("Start the sensors to enable recording.")
        self.session_label.setObjectName("session")
        self.session_label.setWordWrap(True)
        capture.addWidget(self.session_label)
        self.path_label = QtWidgets.QLabel()
        self.path_label.setObjectName("path")
        self.path_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.path_label.setWordWrap(True)
        capture.addWidget(self.path_label)
        self.logs = QtWidgets.QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(450)
        self.logs.setMinimumHeight(32)
        capture.addWidget(self.logs, 1)
        self.tabs.addTab(capture_page, "Capture")

        tuning_page = QtWidgets.QWidget()
        tuning = QtWidgets.QVBoxLayout(tuning_page)
        tuning.setContentsMargins(0, 10, 0, 0)
        tuning.setSpacing(8)
        preview_actions = QtWidgets.QHBoxLayout()
        self.start_preview_button = QtWidgets.QPushButton("Start Camera Preview")
        self.start_preview_button.setObjectName("start")
        self.start_preview_button.clicked.connect(self.start_camera_preview)
        self.stop_preview_button = QtWidgets.QPushButton("Stop Camera Preview")
        self.stop_preview_button.setObjectName("stop")
        self.stop_preview_button.clicked.connect(self.stop_sensors)
        self.auto_camera_button = QtWidgets.QPushButton("Auto Tune")
        self.auto_camera_button.setObjectName("record")
        self.auto_camera_button.setToolTip("Automatically adjust exposure and gain, confirm camera readback, then save fixed values for bag capture")
        self.auto_camera_button.clicked.connect(self.auto_camera_settings)
        self.camera_hz_label = QtWidgets.QLabel("0.0 Hz")
        self.camera_hz_label.setObjectName("state")
        self.camera_hz_label.setAlignment(QtCore.Qt.AlignCenter)
        self.camera_hz_label.setFixedWidth(135)
        preview_actions.addWidget(self.start_preview_button, 1)
        preview_actions.addWidget(self.stop_preview_button, 1)
        preview_actions.addWidget(self.auto_camera_button)
        preview_actions.addWidget(self.camera_hz_label)
        tuning.addLayout(preview_actions)
        overlay_options = QtWidgets.QHBoxLayout()
        self.overlay_check = QtWidgets.QCheckBox("LiDAR Overlay")
        self.overlay_check.setMinimumHeight(34)
        self.overlay_check.setChecked(config["overlay_enabled"])
        self.overlay_check.setToolTip("Project LiDAR points into the camera image; camera preview can start its own optional LiDAR.")
        self.overlay_near_edit = QtWidgets.QDoubleSpinBox()
        self.overlay_far_edit = QtWidgets.QDoubleSpinBox()
        for control in (self.overlay_near_edit, self.overlay_far_edit):
            control.setRange(.1, 300.)
            control.setDecimals(1)
            control.setSingleStep(.5)
            control.setSuffix(" m")
            control.setFixedWidth(105)
            control.setStyleSheet("min-height:25px; padding:3px 5px; font-size:13px")
        self.overlay_near_edit.setValue(config["overlay_near_m"])
        self.overlay_far_edit.setValue(config["overlay_far_m"])
        self.overlay_near_edit.setMaximum(self.overlay_far_edit.value() - .1)
        self.overlay_far_edit.setMinimum(self.overlay_near_edit.value() + .1)
        self.overlay_near_edit.valueChanged.connect(lambda value: self.overlay_far_edit.setMinimum(value + .1))
        self.overlay_far_edit.valueChanged.connect(lambda value: self.overlay_near_edit.setMaximum(value - .1))
        self.overlay_status = QtWidgets.QLabel("Overlay off")
        self.overlay_status.setWordWrap(True)
        self.overlay_status.setStyleSheet("font-size:11px; color:#786781")
        overlay_options.addWidget(self.overlay_check)
        for label, control in (("Near", self.overlay_near_edit), ("Far", self.overlay_far_edit)):
            overlay_options.addWidget(QtWidgets.QLabel(label))
            overlay_options.addWidget(control)
        overlay_options.addWidget(self.overlay_status, 1)
        tuning.addLayout(overlay_options)
        tuning_body = QtWidgets.QHBoxLayout()
        tuning_body.setSpacing(12)
        controls_scroll = QtWidgets.QScrollArea()
        controls_scroll.setWidgetResizable(True)
        controls_scroll.setFixedWidth(305)
        controls = QtWidgets.QWidget()
        controls_box = QtWidgets.QVBoxLayout(controls)
        controls_box.setContentsMargins(0, 0, 5, 0)
        controls_box.setSpacing(8)
        self.tuning_controls = QtWidgets.QGroupBox("Exposure and gain")
        self.tuning_controls.setStyleSheet("QGroupBox {padding:8px 10px 6px;}")
        knobs = QtWidgets.QVBoxLayout(self.tuning_controls)
        knobs.setContentsMargins(8, 8, 8, 8)
        knobs.setSpacing(6)
        self.exposure_edit = QtWidgets.QDoubleSpinBox()
        self.exposure_edit.setRange(10, 90000)
        self.exposure_edit.setDecimals(0)
        self.exposure_edit.setSingleStep(1000)
        self.exposure_edit.setValue(config["exposure_us"])
        self.exposure_edit.setSuffix(" µs")
        self.exposure_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.exposure_slider.setRange(10, 90000)
        self.exposure_slider.setSingleStep(1000)
        self.exposure_slider.setPageStep(10000)
        self.exposure_slider.setValue(round(config["exposure_us"]))
        self.exposure_slider.setMinimumHeight(34)
        self.exposure_slider.valueChanged.connect(self.exposure_edit.setValue)
        self.exposure_edit.valueChanged.connect(lambda value: self.exposure_slider.setValue(round(value)))
        self.gain_edit = QtWidgets.QDoubleSpinBox()
        self.gain_edit.setRange(0, 30)
        self.gain_edit.setDecimals(1)
        self.gain_edit.setSingleStep(.5)
        self.gain_edit.setValue(config["gain_db"])
        self.gain_edit.setSuffix(" dB")
        self.gain_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.gain_slider.setRange(0, 300)
        self.gain_slider.setSingleStep(5)
        self.gain_slider.setPageStep(30)
        self.gain_slider.setValue(round(config["gain_db"] * 10))
        self.gain_slider.setMinimumHeight(34)
        self.gain_slider.valueChanged.connect(lambda value: self.gain_edit.setValue(value / 10))
        self.gain_edit.valueChanged.connect(lambda value: self.gain_slider.setValue(round(value * 10)))
        for title, spin, slider in (("Exposure", self.exposure_edit, self.exposure_slider),
                                    ("Gain", self.gain_edit, self.gain_slider)):
            row = QtWidgets.QHBoxLayout()
            row.addWidget(QtWidgets.QLabel(title))
            row.addWidget(spin, 1)
            knobs.addLayout(row)
            knobs.addWidget(slider)
        self.apply_camera_button = QtWidgets.QPushButton("Save Settings")
        self.apply_camera_button.setObjectName("record")
        self.apply_camera_button.clicked.connect(self.apply_camera_settings)
        knobs.addWidget(self.apply_camera_button)
        controls_box.addWidget(self.tuning_controls)
        self.camera_readback = QtWidgets.QLabel("Camera not running")
        self.camera_readback.setObjectName("cameraReadback")
        self.camera_readback.setWordWrap(True)
        self.tuning_status = QtWidgets.QLabel("Adjust the controls, then apply. Settings are kept for your next capture.")
        self.tuning_status.setWordWrap(True)
        hint = QtWidgets.QLabel("Use shorter exposure to reduce motion blur. Lower gain reduces noise.\n\n"
                               "Auto Tune uses exposure up to 20 ms, then adds gain if needed.\n\n"
                               "Exposure and gain are locked while recording.")
        hint.setWordWrap(True)
        hint.setStyleSheet("font-size:12px; color:#786781")
        controls_box.addWidget(hint)
        controls_box.addStretch()
        controls_scroll.setWidget(controls)
        tuning_body.addWidget(controls_scroll)
        image_column = QtWidgets.QVBoxLayout()
        self.camera_preview = CameraPreview()
        preview_row = QtWidgets.QHBoxLayout()
        preview_row.addWidget(self.camera_preview, 1)
        self.distance_legend = DistanceLegend(config["overlay_near_m"], config["overlay_far_m"])
        self.distance_legend.setVisible(config["overlay_enabled"])
        preview_row.addWidget(self.distance_legend)
        image_column.addLayout(preview_row, 1)
        image_column.addWidget(self.camera_readback)
        image_column.addWidget(self.tuning_status)
        self.camera_metrics = QtWidgets.QLabel("Live preview · Full-resolution images are recorded without changes")
        self.camera_metrics.setWordWrap(True)
        self.camera_metrics.setStyleSheet("font-size:12px; color:#786781")
        image_column.addWidget(self.camera_metrics)
        tuning_body.addLayout(image_column, 1)
        tuning.addLayout(tuning_body, 1)
        self.camera_tab_index = self.tabs.addTab(tuning_page, "Camera Tuning")

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        settings = QtWidgets.QWidget()
        settings.setObjectName("settingsPage")
        settings_layout = QtWidgets.QVBoxLayout(settings)
        settings_layout.setContentsMargins(0, 7, 0, 0)
        self.connection_group = QtWidgets.QGroupBox("Sensor connection")
        form = QtWidgets.QFormLayout(self.connection_group)
        form.setSpacing(9)
        self.workspace_edit = QtWidgets.QLineEdit(config["workspace"])
        self.host_edit = QtWidgets.QLineEdit(config["host_ip"])
        self.host_edit.setPlaceholderText("Leave blank to select the Ethernet IP automatically")
        self.lidar_edit = QtWidgets.QLineEdit(config["lidar_ip"])
        self.serial_edit = QtWidgets.QLineEdit(config["camera_serial"])
        self.esp32_edit = QtWidgets.QLineEdit(config["esp32_port"])
        self.esp32_edit.setPlaceholderText("/dev/ttyUSB0 or /dev/serial/by-id/…")
        self.trace_check = QtWidgets.QCheckBox("Trace LiDAR UDP bind errors with strace")
        self.trace_check.setChecked(config["trace_bind"])
        self.trace_check.setMinimumHeight(32)
        for label, widget in [("ROS workspace", self.workspace_edit), ("Computer Ethernet IP", self.host_edit),
                              ("LiDAR IP", self.lidar_edit), ("Camera serial", self.serial_edit),
                              ("ESP32 USB port", self.esp32_edit),
                              ("Diagnostics", self.trace_check)]:
            form.addRow(label, widget)
        form.addRow("Camera image", QtWidgets.QLabel("Set exposure and gain in Camera Tuning"))
        settings_layout.addWidget(self.connection_group)
        self.storage_group = QtWidgets.QGroupBox("Recording storage")
        storage = QtWidgets.QVBoxLayout(self.storage_group)
        row = QtWidgets.QHBoxLayout()
        self.output_edit = QtWidgets.QLineEdit(config["output_root"])
        self.output_edit.editingFinished.connect(lambda: self.engine.submit("select_output", self.output_edit.text()))
        browse = QtWidgets.QPushButton("Browse…")
        browse.setMinimumHeight(38)
        browse.clicked.connect(self.browse_output)
        row.addWidget(self.output_edit, 1)
        row.addWidget(browse)
        storage.addLayout(row)
        details = QtWidgets.QLabel("Topics: /livox/points · /camera/image_raw · /livox/imu · /camera/camera_info\n"
                                  "MCAP is used when available; otherwise SQLite3. Each recording creates a new folder.\n"
                                  "Start Sensors enables ESP32 PPS / Line3 camera triggering.\n"
                                  "Recording requires stable GPS/PTP lock and camera-to-trigger matching. Clock diagnostics are saved with the bag.")
        details.setWordWrap(True)
        details.setStyleSheet("font-size:11px; color:#786781")
        storage.addWidget(details)
        settings_layout.addWidget(self.storage_group)
        settings_layout.addStretch()
        scroll.setWidget(settings)
        self.tabs.addTab(scroll, "Settings")
        self.tabs.currentChanged.connect(lambda index: self.engine.submit("preview_enabled", index == self.camera_tab_index))
        self.exposure_edit.valueChanged.connect(self.camera_controls_changed)
        self.gain_edit.valueChanged.connect(self.camera_controls_changed)
        self.overlay_check.toggled.connect(self.overlay_controls_changed)
        self.overlay_near_edit.valueChanged.connect(self.overlay_controls_changed)
        self.overlay_far_edit.valueChanged.connect(self.overlay_controls_changed)
        self.statusBar().showMessage("Laptop first · ROS 2 sensor capture")

    def config(self):
        return CaptureConfig(workspace=self.workspace_edit.text(), output_root=self.output_edit.text(),
                             host_ip=self.host_edit.text(), lidar_ip=self.lidar_edit.text(),
                             camera_serial=self.serial_edit.text(), exposure_us=self.exposure_edit.value(),
                             esp32_port=self.esp32_edit.text(),
                             gain_db=self.gain_edit.value(), trace_bind=self.trace_check.isChecked(),
                             overlay_enabled=self.overlay_check.isChecked(), overlay_near_m=self.overlay_near_edit.value(),
                             overlay_far_m=self.overlay_far_edit.value()).normalized()

    def save_settings(self):
        config = self.config()
        self.settings_file.parent.mkdir(parents=True, exist_ok=True)
        self.settings_file.write_text(json.dumps(dataclasses.asdict(config), indent=2) + "\n")
        return config

    def log(self, text):
        self.logs.appendPlainText(f"{datetime.datetime.now():%H:%M:%S}  {text}")

    def start_sensors(self):
        if self.last_snapshot["state"] != "stopped":
            return
        try:
            config = self.save_settings()
            self.apply_snapshot(dict(self.last_snapshot, state="starting", mode="sensors", ready=False, error=""))
            self.engine.submit("start", config)
        except (OSError, ValueError) as error:
            self.log(f"ERROR: {error}")

    def start_camera_preview(self):
        if self.last_snapshot["state"] != "stopped":
            return
        try:
            config = self.save_settings()
            self.apply_snapshot(dict(self.last_snapshot, state="starting", mode="camera", ready=False, error=""))
            self.engine.submit("start_preview", config)
            self.tuning_status.setText("Starting the camera. Waiting for live images…")
        except (OSError, ValueError) as error:
            self.tuning_status.setText(str(error))

    def apply_camera_settings(self):
        if not self.apply_camera_button.isEnabled():
            return
        try:
            config = self.config()
            if self.last_snapshot["state"] == "stopped":
                self.save_settings()
                self.tuning_status.setText("Saved for the next camera preview and capture.")
                return
            self.camera_apply_pending = True
            self.apply_snapshot(self.last_snapshot)
            self.tuning_status.setText("Applying settings and checking camera readback…")
            self.engine.submit("camera_settings", dict(exposure_us=config.exposure_us, gain_db=config.gain_db))
        except (OSError, ValueError) as error:
            self.camera_apply_pending = False
            self.tuning_status.setText(str(error))

    def camera_controls_changed(self, _value=None):
        if self.last_snapshot["state"] == "running" and not self.camera_apply_pending:
            self.tuning_status.setText("Unapplied changes. Choose Apply and Save to update the camera.")
        self.apply_snapshot(self.last_snapshot)

    def auto_camera_settings(self):
        if not self.auto_camera_button.isEnabled():
            return
        self.camera_apply_pending = True
        self.auto_tune_requested = True
        self.apply_snapshot(self.last_snapshot)
        self.tuning_status.setText("Auto tuning exposure and gain… Keep the camera pointed at your capture scene.")
        self.engine.submit("auto_camera")

    def overlay_controls_changed(self, _value=None):
        enabled = self.overlay_check.isChecked()
        self.distance_legend.setVisible(enabled)
        self.distance_legend.set_range(self.overlay_near_edit.value(), self.overlay_far_edit.value())
        self.overlay_status.setText("Preparing LiDAR overlay…" if enabled else "Overlay off")
        self.overlay_timer.start()

    def apply_overlay_settings(self):
        try:
            config = self.config()
            self.engine.submit("overlay_settings", dict(workspace=config.workspace, overlay_enabled=config.overlay_enabled,
                               overlay_near_m=config.overlay_near_m, overlay_far_m=config.overlay_far_m))
        except (OSError, ValueError) as error:
            self.overlay_status.setText(str(error))

    def stop_sensors(self):
        if self.last_snapshot["state"] not in ("starting", "running"):
            return
        camera_only = self.last_snapshot.get("mode") == "camera"
        message = "Stop the camera preview?" if camera_only else "Stop ESP32 pulses and the LiDAR, camera and IMU sensor nodes?"
        if self.last_snapshot["recording"] in ("starting", "recording", "finalizing"):
            message += "\nThe current bag will be finalized before the sensors stop."
        if not self.confirm_action("Stop Camera Preview?" if camera_only else "Stop Sensors?", message):
            return
        self.apply_snapshot(dict(self.last_snapshot, state="stopping", ready=False))
        self.engine.submit("stop")

    def start_recording(self):
        if not self.record_button.isEnabled():
            return
        try:
            config = self.save_settings()
            self.apply_snapshot(dict(self.last_snapshot, recording="starting"))
            self.engine.submit("record", config.output_root)
        except (OSError, ValueError) as error:
            self.log(f"ERROR: {error}")

    def stop_recording(self):
        if self.last_snapshot["recording"] != "recording":
            return
        if not self.confirm_action("Stop Recording?", "Finalize and close the current bag?\nThe sensor nodes will keep running."):
            return
        self.apply_snapshot(dict(self.last_snapshot, recording="finalizing"))
        self.engine.submit("stop_record")

    def confirm_action(self, title, message):
        box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Question, title, message,
                                   QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, self)
        box.setTextFormat(QtCore.Qt.PlainText)
        box.setDefaultButton(QtWidgets.QMessageBox.No)
        box.setEscapeButton(QtWidgets.QMessageBox.No)
        box.button(QtWidgets.QMessageBox.Yes).setText("Yes")
        box.button(QtWidgets.QMessageBox.No).setText("No")
        for button in box.buttons():
            button.setMinimumSize(130, 52)
        return box.exec_() == QtWidgets.QMessageBox.Yes

    def delete_last_bag(self):
        info = self.last_snapshot.get("deletable_bag")
        if not info or not self.delete_button.isEnabled():
            return
        duration = info.get("duration_seconds")
        length = f"{duration:.1f} seconds" if duration is not None else "Unknown duration (partial bag)"
        size = info.get("file_size_bytes", 0) / 1024**2
        message = (f"Permanently delete this bag and all its data files?\n\n{info['path']}\n\n"
                   f"Duration: {length}\nData size: {size:.1f} MiB\n\nThis cannot be undone.")
        if self.confirm_action("Delete Last Bag?", message):
            self.apply_snapshot(dict(self.last_snapshot, deleting=True))
            self.engine.submit("delete", dict(info))

    def browse_output(self):
        folder = QtWidgets.QFileDialog.getExistingDirectory(self, "Choose recording folder", self.output_edit.text())
        if folder:
            self.output_edit.setText(folder)
            self.engine.submit("select_output", folder)

    @QtCore.pyqtSlot(str, object)
    def on_event(self, kind, value):
        if kind == "snapshot":
            self.apply_snapshot(value)
        elif kind == "log":
            self.log(value)
        elif kind == "saved":
            self.statusBar().showMessage(f"{'Bag saved' if value['complete'] else 'Partial bag saved'}: {value['bag']}")
        elif kind == "deleted":
            self.statusBar().showMessage(f"Bag deleted: {value}")
        elif kind == "camera_preview":
            self.camera_preview.set_frame(value["jpeg"])
            self.camera_metrics.setText(f"{value['width']} × {value['height']} · Centre brightness: {value['brightness']:.0f}/255\n"
                                        f"Highlights ≥250: {value['highlights_percent']:.1f}% · Shadows ≤10: {value['shadows_percent']:.1f}% (centre area)")
            overlay = value.get("overlay")
            if self.overlay_check.isChecked() and overlay:
                self.overlay_status.setText(f"{overlay['status']} · {overlay['points']:,} points · {overlay['calibration']}")
        elif kind == "camera_preview_stopped":
            self.camera_preview.clear_frame()
            self.camera_metrics.setText("Camera preview stopped")
        elif kind == "camera_preview_error":
            self.camera_metrics.setText("Preview error: " + value)
        elif kind == "overlay_settings_result":
            if not value["successful"]:
                self.overlay_status.setText(value["message"])
                blocker = QtCore.QSignalBlocker(self.overlay_check)
                self.overlay_check.setChecked(value["enabled"])
                self.distance_legend.setVisible(value["enabled"])
            else:
                try:
                    data = json.loads(self.settings_file.read_text()) if self.settings_file.is_file() else dataclasses.asdict(self.config())
                    data.update(overlay_enabled=value["enabled"], overlay_near_m=value["overlay_near_m"], overlay_far_m=value["overlay_far_m"])
                    self.settings_file.parent.mkdir(parents=True, exist_ok=True)
                    self.settings_file.write_text(json.dumps(data, indent=2) + "\n")
                except (OSError, ValueError) as error:
                    self.overlay_status.setText(f"Cannot save overlay preferences: {error}")
        elif kind == "camera_update_result":
            self.camera_apply_pending = False
            self.auto_tune_requested = False
            self.last_snapshot = dict(self.last_snapshot, auto_tune=None, camera_update_pending=False)
            message = value["message"]
            if value["successful"]:
                self.last_snapshot["camera_requested_settings"] = dict(exposure_us=value["exposure_us"], gain_db=value["gain_db"])
                self.exposure_edit.setValue(value["exposure_us"])
                self.gain_edit.setValue(value["gain_db"])
                try:
                    self.save_settings()
                    message += ". Settings saved."
                except (OSError, ValueError) as error:
                    message += f". Cannot save settings: {error}"
            self.tuning_status.setText(message)
            self.apply_snapshot(self.last_snapshot)
        elif kind == "finished":
            self.shutdown_complete = True
            if self.closing:
                self.close()

    def apply_snapshot(self, snapshot):
        previous_state = self.last_snapshot["state"]
        self.last_snapshot = snapshot
        state, recording = snapshot["state"], snapshot["recording"]
        sync = snapshot.get("sync", {})
        sync_state = sync.get("state", "stopped")
        if self.demo:
            sync_text = "DEMO · No ESP32 hardware is accessed."
        elif snapshot.get("mode") == "camera" and state != "stopped":
            sync_text = "Camera preview · Free-running · ESP32 sync off"
        elif sync.get("error"):
            sync_text = "ESP32 error: " + sync["error"]
        elif state == "stopped":
            sync_text = ("ESP32 stopped · X acknowledged · Pulse outputs off" if sync.get("stop_acknowledged")
                         else "ESP32 sync is off. Start Sensors to arm the clock.")
        elif sync_state == "running":
            sync_text = (f"ESP32 active · PPS {sync.get('pps_hz', 0):.1f} Hz · Camera trigger {sync.get('trigger_hz', 0):.1f} Hz"
                         f" · Heartbeats {sync.get('heartbeat_count', 0)}")
            lock = snapshot.get("time_lock", {})
            mapping = snapshot.get("camera_mapping", {})
            sync_text += (f" · {lock.get('source')} lock verified" if lock.get("time_lock_verified")
                          else " · " + lock.get("reason", "Waiting for GPS/PTP verification"))
            sync_text += " · Camera timestamps matched" if mapping.get("ready") else " · Waiting for camera trigger match"
        else:
            sync_text = {"connecting": "Connecting ESP32 and stopping previous pulses…",
                         "waiting_for_camera": "ESP32 ready · Waiting for Line3 camera trigger configuration…",
                         "armed": "ESP32 armed · Waiting for the scheduled first PPS…"}.get(sync_state, "Stopping ESP32 pulses…" if state == "stopping" else "Preparing ESP32 sync…")
        self.sync_label.setText(sync_text)
        busy = recording in ("starting", "recording", "finalizing")
        camera_only = snapshot.get("mode") == "camera"
        tuning_busy = self.camera_apply_pending or snapshot.get("camera_update_pending", False)
        auto_tuning = self.auto_tune_requested or snapshot.get("auto_tune") is not None
        requested = snapshot.get("camera_requested_settings")
        tuning_dirty = (state == "running" and requested is not None
                        and (abs(self.exposure_edit.value() - requested["exposure_us"]) > .5
                             or abs(self.gain_edit.value() - requested["gain_db"]) > .05))
        deleting = snapshot.get("deleting", False)
        self.start_button.setEnabled(state == "stopped" and not self.closing and not deleting)
        self.stop_button.setEnabled(state in ("starting", "running") and not self.closing and not deleting)
        self.record_button.setEnabled(state == "running" and not camera_only and snapshot.get("ready", False) and not busy
                                      and not tuning_busy and not tuning_dirty and not self.closing and not deleting)
        self.stop_record_button.setEnabled(recording == "recording" and state != "stopping" and not self.closing and not deleting)
        self.delete_button.setEnabled(bool(snapshot.get("deletable_bag")) and not busy and not deleting
                                      and state not in ("starting", "stopping") and not self.closing)
        self.connection_group.setEnabled(state == "stopped" and not self.closing)
        self.storage_group.setEnabled(not busy and not self.closing)
        self.start_preview_button.setEnabled(state == "stopped" and not deleting and not self.closing)
        self.stop_preview_button.setEnabled(camera_only and state in ("starting", "running") and not self.closing)
        self.auto_camera_button.setEnabled(state == "running" and snapshot.get("camera_ready", False)
                                           and not busy and not tuning_busy and not self.closing)
        self.auto_camera_button.setText("Auto tuning…" if auto_tuning else "Auto Tune")
        self.tuning_controls.setEnabled(not busy and not tuning_busy and state in ("stopped", "running") and not self.closing)
        self.apply_camera_button.setText("Applying…" if tuning_busy else "Save Settings" if state == "stopped" else "Apply and Save")
        self.apply_camera_button.setEnabled(not busy and not tuning_busy and not self.closing
                                           and (state == "stopped" or state == "running" and snapshot.get("camera_ready", False)))
        actual = snapshot.get("camera_settings")
        if previous_state == "starting" and state == "running":
            self.tuning_status.setText("Camera is live. Adjust exposure and gain, then apply the settings.")
        if snapshot.get("auto_tune"):
            progress = snapshot["auto_tune"]
            brightness = progress.get("brightness")
            self.tuning_status.setText(f"Auto tuning · Step {progress['iteration']}"
                                      + (f" · Centre brightness: {brightness:.0f}/255" if brightness is not None else " · Measuring the scene…"))
        if self.overlay_check.isChecked() and snapshot.get("overlay_error"):
            self.overlay_status.setText(snapshot["overlay_error"])
        self.overlay_check.setEnabled(state not in ("starting", "stopping") and not self.closing)
        self.overlay_near_edit.setEnabled(not self.closing)
        self.overlay_far_edit.setEnabled(not self.closing)
        if actual and state == "running":
            self.camera_readback.setText(f"Camera readback: {actual['exposure_us']:,.0f} µs · {actual['gain_db']:.1f} dB")
        else:
            self.camera_readback.setText("Waiting for camera readback…" if state == "starting" else "Camera not running")
        camera_rate = snapshot.get("rates", {}).get("/camera/image_raw", {})
        self.camera_hz_label.setText(f"{camera_rate.get('hz', 0):.1f} Hz")
        self.state_label.setText("CLOSING…" if self.closing else "RECORDING" if recording == "recording" else
                                 "CAMERA PREVIEW" if camera_only and state == "running" else state.upper())
        for topic, card in self.cards.items():
            card.update_rate(snapshot.get("rates", {}).get(topic, {}), state)
        if recording == "recording":
            elapsed = int(snapshot.get("elapsed", 0))
            mib = snapshot.get("bytes", 0) / 1024**2
            self.session_label.setText(f"● RECORDING   {elapsed // 60:02d}:{elapsed % 60:02d}   ·   {mib:.1f} MiB received payload")
            self.session_label.setStyleSheet("color:#962A8B; background:#FCF3FA; border-color:#DDB7D9; font-weight:700")
        else:
            self.session_label.setStyleSheet("")
            message = ("Finalizing the bag. Please wait…" if recording == "finalizing" else
                       "Opening a new recording…" if recording == "starting" else
                       "Stopping sensor nodes…" if state == "stopping" else
                       "Starting camera preview…" if camera_only and state == "starting" else
                       "Starting sensors. Waiting for LiDAR, camera and IMU…" if state == "starting" else
                       "Camera preview is live. Adjust exposure and gain in Camera Tuning." if camera_only and state == "running" else
                       "Apply camera changes in Camera Tuning before recording." if tuning_dirty else
                       "All streams are live. Ready to record." if snapshot.get("ready") else
                       "Waiting for all streams and camera intrinsics." if state == "running" else
                       "Start the sensors to enable recording.")
            summary = snapshot.get("summary")
            if summary and recording == "idle" and state not in ("starting", "stopping"):
                size = summary.get("file_size_bytes", 0) / 1024**2
                message = ("Bag saved" if summary["complete"] else "Partial bag saved") + f" · {summary['duration_seconds']:.1f} s · {size:.1f} MiB · {message}"
            if snapshot.get("error"):
                message = "Error: " + snapshot["error"]
            elif snapshot.get("info_error"):
                message = snapshot["info_error"]
            self.session_label.setText(message)
        path = snapshot.get("bag") or self.output_edit.text()
        self.path_label.setText("Bag: " + path if snapshot.get("bag") else "Save folder: " + path)

    def closeEvent(self, event):
        if self.shutdown_complete:
            self.engine.join(timeout=1)
            event.accept()
            return
        if not self.closing:
            if (self.last_snapshot["state"] != "stopped" or self.last_snapshot["recording"] != "idle") and not self.close_confirmed:
                if not self.confirm_action("Close Sensor Capture?", "Finalize any recording, stop the sensors and close this window?"):
                    event.ignore()
                    return
            self.closing = True
            self.log("Closing: finalizing any recording, then stopping the sensors…")
            self.apply_snapshot(self.last_snapshot)
            self.engine.submit("shutdown")
        event.ignore()

    def request_shutdown(self):
        self.close_confirmed = True
        self.close()


# MID360S single-screen controls v4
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

"""Field controls for the existing MID-360S capture window (PyQt5)."""
import inspect
import re
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager

from PyQt5 import QtCore, QtGui, QtWidgets


DAY_EXPOSURE_US = 2000.0
DAY_GAIN_DB = 0.0
HINT = "F2  Start/stop sensors   •   F4  LiDAR overlay   •   F7  Auto-tune   •   F9  Start/stop recording"


class BagReadout(QtWidgets.QFrame):
    def __init__(self):
        super().__init__()
        self.setObjectName("bagReadout")
        grid = QtWidgets.QGridLayout(self)
        grid.setContentsMargins(15, 7, 15, 8)
        grid.setHorizontalSpacing(18)
        grid.setVerticalSpacing(1)
        self.session = QtWidgets.QLabel("No bag")
        self.name = QtWidgets.QLabel()
        self.name.setMinimumWidth(0)
        self.name.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        self.elapsed = QtWidgets.QLabel("00:00:00")
        self.bytes = QtWidgets.QLabel("0 B")
        for col, (caption, value) in enumerate(((self.session, self.name),
                                                (QtWidgets.QLabel("Recording time"), self.elapsed),
                                                (QtWidgets.QLabel("Bag size"), self.bytes))):
            caption.setProperty("metric", "label")
            value.setProperty("metric", "value")
            grid.addWidget(caption, 0, col)
            grid.addWidget(value, 1, col)
            grid.setColumnStretch(col, (4, 3, 2)[col])
        self.setStyleSheet("""
            QFrame#bagReadout {background-color: #51247A; border-radius: 6px;}
            QFrame#bagReadout QLabel {background: transparent; border: none; color: white;}
            QFrame#bagReadout QLabel[metric="label"] {color: #F3EBFA; font-size: 13px;}
            QFrame#bagReadout QLabel[metric="value"] {font-size: 20px; font-weight: 600;}
        """)
        self.run = None
        self.reading = None
        self.last_read = 0.0
        self.final = False
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bag-size")
        pool = self.pool
        self.destroyed.connect(lambda: pool.shutdown(wait=False, cancel_futures=True))
        self.bytes.setToolTip("Total file size in the bag folder, including split files and metadata.")

    def update_run(self, run, now):
        if run is None:
            return
        if self.run is not run:
            new_bag = self.run is None or (self.run.path, self.run.started) != (run.path, run.started)
            if new_bag:
                self.bytes.setText("…")
            self.run = run
            self.final = False
            self.last_read = float("-inf")
            self.session.setText("Recording" if run.stopped is None else "Last bag")
            self.name.setToolTip(str(run.path))
        name = self.name.fontMetrics().elidedText(run.path.name, QtCore.Qt.ElideMiddle,
                                                  max(1, self.name.contentsRect().width()))
        self.name.setText(name)
        end = now if run.stopped is None else run.stopped
        self.elapsed.setText(field_duration(end - run.started))
        if self.reading is not None and self.reading.done():
            # A scan started before a close or a new recording can finish afterwards.
            if self.read_run is run:
                try:
                    self.bytes.setText(field_size(self.reading.result()))
                    self.final = run.stopped is not None
                except OSError:
                    self.bytes.setText("Unavailable")
            self.reading = None
        if not self.final and self.reading is None and now - self.last_read >= 1.0:
            self.read_run = run
            self.reading = self.pool.submit(bag_directory_size, run.path)
            self.last_read = now


def bind_capture_key(page, key, button):
    shortcut = QtWidgets.QShortcut(QtGui.QKeySequence(key), page)
    shortcut.setContext(QtCore.Qt.WindowShortcut)
    shortcut.setAutoRepeat(False)

    def activate():
        if (page.isVisible() and button.isEnabled()
                and QtWidgets.QApplication.activeModalWidget() is None
                and QtWidgets.QApplication.activePopupWidget() is None):
            button.click()

    shortcut.activated.connect(activate)


class FieldToggle(QtWidgets.QPushButton):
    def __init__(self, page, key, name, tip, checked):
        super().__init__(page)
        self.key_label = key
        self.label = name
        self.setCheckable(True)
        self.setAccessibleName(name)
        self.setToolTip(tip)
        self.setAccessibleDescription(tip)
        self.setMinimumHeight(38)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
        self.setStyleSheet("""
            QPushButton {background: #FFFFFF; color: #45374F; border: 1px solid #84738F;
                         border-radius: 5px; padding: 2px 6px; font-weight: 600;}
            QPushButton:checked {background: #EDE4F4; color: #51247A; border-color: #51247A;}
            QPushButton:focus {border: 2px solid #74529A;}
            QPushButton:disabled {background: #EBE8ED; color: #62556B; border-color: #C9C2CE;}
        """)
        self.setChecked(checked)
        self.show_state(checked)
        self.toggled.connect(self.show_state)
        bind_capture_key(page, key, self)

    def show_state(self, checked):
        self.setText(f"{self.key_label} · {self.label} · {'On' if checked else 'Off'}")


class FieldControls(QtWidgets.QWidget):
    def __init__(self, page):
        super().__init__(page)
        grid = QtWidgets.QGridLayout(self)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(16)
        self.readout = BagReadout()
        grid.addWidget(self.readout, 0, 0, 1, 2)
        self.sensors = QtWidgets.QPushButton(self)
        self.bag = QtWidgets.QPushButton(self)
        self.sensors.setStyleSheet("""
            QPushButton {background: #51247A; color: white; border-radius: 5px;
                         border: 1px solid #51247A; font-weight: 600;}
            QPushButton:focus {border: 2px solid #946FC0;}
            QPushButton:disabled {background: #EAE5EF; color: #61556A; border-color: #DAD3E0;}
        """)
        for col, (button, key) in enumerate(((self.sensors, "F2"), (self.bag, "F9"))):
            button.setMinimumHeight(46)
            grid.addWidget(button, 1, col)
            grid.setColumnStretch(col, 1)
            bind_capture_key(page, key, button)
        self.hint = QtWidgets.QLabel(HINT, self)
        self.hint.setWordWrap(True)
        grid.addWidget(self.hint, 2, 0, 1, 2)
        self.set_state(False, False, False, False)

    def set_state(self, running, recording, sensors_enabled, bag_enabled):
        self.sensors.setText("F2 · Stop Sensors" if running else "F2 · Start Sensors")
        self.bag.setText("F9 · RECORDING · Stop" if recording else "F9 · Record Bag")
        self.sensors.setEnabled(sensors_enabled)
        self.bag.setEnabled(bag_enabled)
        if self.bag.property("recording") != recording:
            self.bag.setProperty("recording", recording)
            self.bag.setStyleSheet(
                "QPushButton {background: #932e37; color: white; font-weight: 700}"
                if recording else
                "QPushButton {background: #F5F0FA; color: #51247A; font-weight: 600; "
                "border: 1px solid #76548F; border-radius: 5px;} "
                "QPushButton:disabled {color: #776B7E; border-color: #DAD3E0;}"
            )


def normalized(label):
    return " ".join(re.findall(r"[a-z0-9]+", label.casefold()))


def page_content(page):
    if isinstance(page, QtWidgets.QScrollArea):
        return page.widget()
    return page


def get_button(page, labels):
    buttons = page.findChildren(QtWidgets.QAbstractButton)
    for label in labels:
        matches = [b for b in buttons if normalized(b.text()) == label]
        if len(matches) == 1:
            return matches[0]
    raise ValueError(f"The Capture tab is missing the {labels[0]!r} button.")


def get_preview(page):
    labels = page.findChildren(QtWidgets.QLabel)
    for label in labels:
        if "start camera preview to see live images" in label.text().casefold():
            return label
    candidates = [label for label in labels if
                  any(word in type(label).__name__.lower() for word in ("preview", "image"))]
    if len(candidates) == 1:
        return candidates[0]
    raise ValueError("Could not find the camera preview on the Camera Tuning tab.")


def get_pages(window):
    for tabs in window.findChildren(QtWidgets.QTabWidget):
        labels = [normalized(tabs.tabText(i)) for i in range(tabs.count())]
        capture = next((i for i, s in enumerate(labels) if s in ("capture", "sensor capture")), None)
        camera = next((i for i, s in enumerate(labels) if "camera" in s), None)
        if capture is not None and camera is not None and capture != camera:
            return tabs, capture, camera
    raise ValueError("Could not find both the Capture and Camera Tuning tabs.")


@contextmanager
def operator_action(window, expected_titles):
    """One deliberate click accepts just the usual confirmation for that action."""
    original = getattr(window, "confirm_action", None)
    if original is None:
        yield
        return
    had_override = "confirm_action" in vars(window)

    def confirm(*args, **kwargs):
        title = args[0] if args else kwargs.get("title", "")
        if isinstance(title, str) and normalized(title) in expected_titles:
            return True
        return original(*args, **kwargs)

    window.confirm_action = confirm
    try:
        yield
    finally:
        if had_override:
            window.confirm_action = original
        else:
            del window.confirm_action


class FieldView(QtCore.QObject):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.state = getattr(window, "field_state", None)
        self.tabs, capture_ix, preview_ix = get_pages(window)
        capture_page = self.tabs.widget(capture_ix)
        self.preview_page = self.tabs.widget(preview_ix)
        original_capture = page_content(capture_page)
        original_camera = page_content(self.preview_page)
        self.start = get_button(capture_page, ("start sensors",))
        self.stop = get_button(capture_page, ("stop sensors",))
        self.record = get_button(capture_page, ("record bag", "start recording"))
        self.finish = get_button(capture_page, ("stop recording", "stop bag"))
        preview = get_preview(self.preview_page)
        overlay = getattr(window, "overlay_check", None)
        if not isinstance(overlay, QtWidgets.QCheckBox):
            raise ValueError("Could not find the LiDAR Overlay checkbox.")
        if not original_capture.layout() or not original_camera.layout():
            raise ValueError("Could not read the layouts of the Capture and Camera Tuning tabs.")

        # Keep the original widgets, connections, worker and tab indices alive.
        # Leaving the camera tab selected also keeps its preview subscription active.
        self.tuning = QtWidgets.QWidget(original_camera)
        self.tuning.setLayout(original_camera.layout())
        self.tuning.hide()
        capture_side = QtWidgets.QWidget()
        capture_side.setLayout(original_capture.layout())
        parking = QtWidgets.QWidget(capture_side)
        parking.hide()
        for button in (self.start, self.stop, self.record, self.finish):
            button.setParent(parking)

        layout = QtWidgets.QVBoxLayout(original_camera)
        self.controls = FieldControls(self.preview_page)
        layout.addWidget(self.controls)
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal, original_camera)
        split.setChildrenCollapsible(False)
        layout.addWidget(split, 1)
        camera_side = QtWidgets.QWidget()
        camera_layout = QtWidgets.QVBoxLayout(camera_side)
        camera_layout.setContentsMargins(0, 0, 0, 0)
        camera_layout.addWidget(preview, 1)
        preview.setMinimumSize(160, 100)
        preview.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
        preview.show()
        switches = QtWidgets.QGridLayout()
        switches.setColumnStretch(0, 1)
        switches.setColumnStretch(1, 1)
        self.overlay_button = FieldToggle(
            self.preview_page, "F4", "LiDAR Overlay",
            "Show or hide LiDAR points on the camera preview. LiDAR recording continues either way.",
            overlay.isChecked(),
        )
        # The original checkbox still drives the capture application's overlay and settings.
        overlay.hide()
        self.overlay_button.clicked.connect(overlay.setChecked)
        overlay.toggled.connect(self.overlay_button.setChecked)
        switches.addWidget(self.overlay_button, 0, 0)
        self.auto_tune = FieldToggle(
            self.preview_page, "F7", "Auto-tune",
            "Adapt to daylight or low light, up to 10 ms exposure and 30 dB gain. "
            "During recording, this changes the preference for the next idle period.",
            self.state is not None and self.state.tuning_supported and self.state.tune_enabled,
        )
        self.auto_tune.clicked.connect(self.set_idle_tuning)
        switches.addWidget(self.auto_tune, 0, 1)
        overlay_status = getattr(window, "overlay_status", None)
        if isinstance(overlay_status, QtWidgets.QLabel):
            overlay_status.setWordWrap(True)
            switches.addWidget(overlay_status, 1, 0, QtCore.Qt.AlignTop)
            overlay_status.show()
        self.camera_state = QtWidgets.QLabel("Waiting for camera")
        self.camera_state.setWordWrap(True)
        switches.addWidget(self.camera_state, 1, 1, QtCore.Qt.AlignTop)
        camera_layout.addLayout(switches)
        split.addWidget(camera_side)
        scroll = QtWidgets.QScrollArea()
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(240)
        scroll.setWidget(capture_side)
        split.addWidget(scroll)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([680, 400])

        self.last_action = {self.controls.sensors: 0.0, self.controls.bag: 0.0}
        self.controls.sensors.clicked.connect(self.toggle_sensors)
        self.controls.bag.clicked.connect(self.toggle_bag)
        # Keep tab names intact: some versions test the text as well as the index
        # when deciding whether to send preview frames.
        self.nav_actions = {}
        if self.tabs.count() > 2:
            nav = QtWidgets.QToolBar(window)
            nav.setMovable(False)
            nav.setFloatable(False)
            window.addToolBar(nav)
            group = QtWidgets.QActionGroup(nav)
            for ix in [preview_ix] + [i for i in range(self.tabs.count())
                                     if i not in (capture_ix, preview_ix)]:
                title = "Capture" if ix == preview_ix else self.tabs.tabText(ix)
                action = nav.addAction(title)
                group.addAction(action)
                action.setCheckable(True)
                action.triggered.connect(lambda checked, i=ix: self.tabs.setCurrentIndex(i))
                self.nav_actions[ix] = action
        self.tabs.setCurrentWidget(self.preview_page)
        self.tabs.setTabVisible(capture_ix, False)
        self.tabs.tabBar().hide()
        self.tabs.currentChanged.connect(
            lambda ix: self.tabs.setCurrentWidget(self.preview_page) if ix == capture_ix else None
        )
        overlay.setChecked(True)
        self.refresh()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(120)

    def refresh(self):
        now = time.monotonic()
        for ix, action in self.nav_actions.items():
            action.setChecked(self.tabs.currentIndex() == ix)
            action.setEnabled(self.tabs.isTabEnabled(ix) and self.tabs.isTabVisible(ix))
        can_sense = self.start.isEnabled() or self.stop.isEnabled()
        can_record = self.record.isEnabled() or self.finish.isEnabled()
        run = self.state.bag if self.state is not None else None
        recording = (run is not None and run.stopped is None) or self.finish.isEnabled()
        pending = self.state is not None and self.state.record_pending
        running = self.stop.isEnabled()
        self.controls.set_state(
            running, recording,
            can_sense and now - self.last_action[self.controls.sensors] >= .4,
            can_record and not pending and now - self.last_action[self.controls.bag] >= .4,
        )
        self.controls.readout.update_run(run, now)
        self.overlay_button.setChecked(self.window.overlay_check.isChecked())
        supports_tuning = self.state is not None and self.state.tuning_supported
        self.auto_tune.setEnabled(supports_tuning)
        self.auto_tune.setChecked(supports_tuning and self.state.tune_enabled)
        if self.state is None:
            self.camera_state.setText("Capture engine unavailable")
            return
        status = self.state.camera_status
        if recording:
            status = "Locked for recording"
        elif pending:
            status = "Preparing to record"
        elif not running:
            status = "Waiting for sensors"
        elif not self.state.tuning_supported:
            status = "Live tuning unavailable in this capture engine"
        elif not self.state.tune_enabled:
            status = "Manual hold"
        if running and self.state.camera_values:
            us, gain = self.state.camera_values
            status += f"\n{us / 1000:.2f} ms  ·  {gain:.1f} dB"
        self.camera_state.setText(status)
        self.camera_state.setToolTip(status)

    def set_idle_tuning(self, enabled):
        if self.state is not None:
            self.state.tune_enabled = enabled
            if enabled:
                self.state.retry += 1

    def dispatch(self, control, button, titles):
        if not control.isEnabled() or not button.isEnabled():
            return
        self.last_action[control] = time.monotonic()
        control.setEnabled(False)
        with operator_action(self.window, titles):
            button.click()
        self.refresh()

    def toggle_sensors(self):
        if self.stop.isEnabled():
            self.dispatch(self.controls.sensors, self.stop, ("stop sensors", "stop all sensors"))
        else:
            self.dispatch(self.controls.sensors, self.start, ("start sensors", "start all sensors"))

    def toggle_bag(self):
        if self.finish.isEnabled():
            self.dispatch(self.controls.bag, self.finish, ("stop recording", "stop bag recording"))
        else:
            self.dispatch(self.controls.bag, self.record,
                          ("record bag", "start recording", "start bag recording"))


def use_field_window(base):
    constructor = inspect.signature(base.__init__)

    class FieldWindow(base):
        def apply_snapshot(self, snapshot):
            # Field controls own tuning; keep the hidden original editors in sync.
            if getattr(self, "field_view", None) is not None:
                requested = snapshot.get("camera_requested_settings")
                if requested is not None:
                    blockers = (QtCore.QSignalBlocker(self.exposure_edit),
                                QtCore.QSignalBlocker(self.gain_edit))
                    self.exposure_edit.setValue(requested["exposure_us"])
                    self.gain_edit.setValue(requested["gain_db"])
                    del blockers
            return super().apply_snapshot(snapshot)

        def __init__(self, *args, **kwargs):
            if "engine_factory" in constructor.parameters:
                bound = constructor.bind(self, *args, **kwargs)
                bound.apply_defaults()
                factory = bound.arguments["engine_factory"]

                def field_factory(*args, **kwargs):
                    engine = factory(*args, **kwargs)
                    if hasattr(engine, "writer") and any(callable(getattr(engine, name, None)) for name in
                                                        ("_poll_camera_update", "_poll_process")):
                        self.field_state = FieldState()
                        FieldEngineMonitor(engine, self.field_state)
                    return engine

                bound.arguments["engine_factory"] = field_factory
                base.__init__(*bound.args, **bound.kwargs)
            else:
                super().__init__(*args, **kwargs)
            try:
                self.field_view = FieldView(self)
            except ValueError as error:
                # All compatibility checks run before widgets are moved.
                message = f"Using the original layout. {error}"
                print(message, file=sys.stderr)
                self.statusBar().showMessage(message)
                self.field_view = None
    return FieldWindow

CaptureWindow = use_field_window(CaptureWindow)



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=Path(CaptureConfig().workspace))
    parser.add_argument("--settings-file", type=Path, default=Path(__file__).with_name("capture_gui_settings.json"))
    parser.add_argument("--demo", action="store_true", help="Use small simulated sensor messages without accessing hardware or DDS")
    parser.add_argument("--fullscreen", action="store_true", help="Start in full-screen mode for a touchscreen")
    parser.add_argument("--screenshot", type=Path, help="Save a rendered demo screenshot and exit (requires --demo)")
    args = parser.parse_args()
    if args.screenshot and not args.demo:
        parser.error("--screenshot requires --demo")
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    app = QtWidgets.QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    palette = app.palette()
    for role, colour in [(QtGui.QPalette.Window, "#F7F5FA"), (QtGui.QPalette.WindowText, "#2D2338"),
                         (QtGui.QPalette.Base, "#FFFFFF"), (QtGui.QPalette.Text, "#2D2338"),
                         (QtGui.QPalette.Button, "#FFFFFF"), (QtGui.QPalette.ButtonText, "#51247A"),
                         (QtGui.QPalette.Highlight, UQ_COLOURS["purple"]),
                         (QtGui.QPalette.HighlightedText, "#FFFFFF"), (QtGui.QPalette.Link, UQ_COLOURS["purple"])]:
        palette.setColor(role, QtGui.QColor(colour))
    app.setPalette(palette)
    app.setStyleSheet(STYLE)
    window = CaptureWindow(args.workspace, args.settings_file, args.demo)
    signal.signal(signal.SIGINT, lambda *_: window.request_shutdown())
    signal.signal(signal.SIGTERM, lambda *_: window.request_shutdown())
    window.showFullScreen() if args.fullscreen else window.show()
    if args.screenshot:
        QtCore.QTimer.singleShot(50, window.start_sensors)
        def save_and_close():
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            if not window.grab().save(str(args.screenshot)):
                window.log("ERROR: Cannot save the screenshot")
            window.request_shutdown()
        QtCore.QTimer.singleShot(2400, save_and_close)
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
