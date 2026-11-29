"""Field controls for the existing MID-360S capture window (PyQt5)."""
import inspect
import re
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager

from PyQt5 import QtCore, QtGui, QtWidgets
from field_runtime import FieldState, FieldEngineMonitor, bag_directory_size, field_duration, field_size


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
