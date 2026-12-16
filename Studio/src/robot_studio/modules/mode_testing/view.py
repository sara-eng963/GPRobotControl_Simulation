"""Mode Testing page: isolated initialization and regression profile preview."""
from PySide6.QtCore import Signal
from ...communication.protocol import MotorSettings, SettlingSettings, MotionProfile
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QFormLayout, QGroupBox, QLabel,
    QPushButton, QComboBox, QScrollArea, QSpinBox,
)


# Source: hardware/motor-regression 8839bff, DMODE1/3/7.
# These are historical candidate profiles, not user-adjustable demands.
PROFILES = {
    1: "Position: 131072-count steps; "
       "2 absolute rounds and 2 relative moves (10 moves).",
    3: "Velocity: 30/50 raw demands; "
       "3 bidirectional rounds plus live speed changes (9 moves, 7 zero stops).",
    7: "Interpolation: 16384-count amplitude; 2 ms period; 2 s legs; "
       "0.5 s holds; 4500 cycles / 9 s per block. Rounds are joint-specific.",
}


class ModeTestingView(QWidget):
    initialize_requested = Signal()
    prepare_requested = Signal()
    start_requested = Signal()
    stop_requested = Signal()
    settings_changed = Signal()

    def __init__(self):
        super().__init__()
        self._node = None
        self._state = 0
        self._prepared_mode = 0
        self._prepared_settling = None
        self._dirty = True
        self._available = False
        layout = QVBoxLayout(self)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        body = QVBoxLayout(content)
        scroll.setWidget(content)
        layout.addWidget(scroll)

        config = QGroupBox("Motor Configuration (last initialization readback)")
        form = QFormLayout(config)
        self.node_label = QLabel("Detect motor first")
        form.addRow("Detected node", self.node_label)
        self.inputs = {}
        for key, label, values, default in (
            ("producer", "Set motor heartbeat (ms)", (100, 1000), 1000),
            ("consumer_timeout", "Set consumer timeout (ms)", (1000, 2000), 2000),
            ("current_limit", "Set current limit (raw)", (3503, 7003), 3503),
            ("profile_velocity", "Set profile velocity (raw)", (0, 100), 100),
            ("profile_acceleration", "Set profile acceleration (raw)", (100, 1000), 1000),
        ):
            control = QComboBox()
            for value in values:
                control.addItem(str(value), value)
            control.setCurrentIndex(control.findData(default))
            control.currentIndexChanged.connect(self._settings_changed)
            self.inputs[key] = control
            form.addRow(label, control)
        self.heartbeat_label = QLabel("Inactive")
        form.addRow("Controller heartbeat", self.heartbeat_label)
        self.values = {}
        for key, label in (
            ("producer", "Motor heartbeat (ms)"),
            ("consumer", "Consumer node / timeout (ms)"),
            ("current_limit", "Current limit (raw)"),
            ("voltage", "Supply voltage (V, raw)"),
            ("profile_velocity", "Profile velocity (raw)"),
            ("profile_acceleration", "Profile acceleration (raw)"),
            ("mode", "Requested mode"),
            ("nmt", "NMT state"),
            ("cw", "Controlword"),
            ("sw", "Statusword"),
            ("pwm", "PWM (raw)"),
            ("alarm", "Alarm"),
            ("sync", "SYNC state"),
            ("cache", "Position demand (raw)"),
            ("velocity_target", "Velocity demand (raw)"),
            ("position", "Position feedback (counts)"),
            ("velocity", "Velocity feedback (raw)"),
            ("current", "Current feedback (raw)"),
        ):
            value = QLabel("—")
            self.values[key] = value
            form.addRow(label, value)
        self.initialize_button = QPushButton("Initialize Motor")
        self.initialize_button.clicked.connect(self.initialize_requested.emit)
        self.initialize_button.setEnabled(False)
        form.addRow(self.initialize_button)
        self.status = QLabel("Not initialized")
        self.status.setWordWrap(True)
        form.addRow(self.status)
        note = QLabel("Temporary common settings, independent of mode. "
                      "Voltage is measured, not commanded. Current increase is refused. "
                      "Mode 1 and 3 regression profiles; Mode 7 timing qualification pending.")
        note.setWordWrap(True)
        form.addRow(note)
        body.addWidget(config)

        test = QGroupBox("Mode Testing")
        modes = QFormLayout(test)
        self.mode = QComboBox()
        for n, label in ((1, "Mode 1 — Position"), (3, "Mode 3 — Velocity"),
                         (7, "Mode 7 — Interpolated position")):
            self.mode.addItem(label, n)
        modes.addRow("Mode", self.mode)
        self.profile = QLabel()
        self.profile.setWordWrap(True)
        modes.addRow("Regression profile", self.profile)
        self.settling_group = QGroupBox("Mode 3 final settling")
        settling_form = QFormLayout(self.settling_group)
        self.settling_inputs = {}
        for key, label, low, high, initial, step in (
            ("timeout_ms", "Timeout (ms)", 1200, 2400, 1200, 100),
            ("samples", "Consecutive stationary samples", 3, 8, 3, 1),
            ("interval_ms", "Sample interval (ms)", 20, 100, 20, 10),
        ):
            box = QSpinBox()
            box.setRange(low, high)
            box.setSingleStep(step)
            box.setValue(initial)
            box.valueChanged.connect(self._settling_changed)
            self.settling_inputs[key] = box
            settling_form.addRow(label, box)
        settling_form.addRow(QLabel("Stationary velocity: ±1 raw (unchanged)"))
        modes.addRow(self.settling_group)
        self.motion_group = QGroupBox("Mode 7 trajectory")
        motion_form = QFormLayout(self.motion_group)
        self.motion_inputs = {}
        for key,label,low,high,initial,step in (
            ("amplitude","Amplitude (counts)",1,16384,16384,1),
            ("leg_ms","Leg duration (ms)",2000,4000,2000,2),
            ("hold_ms","Hold duration (ms)",500,1000,500,2),
            ("rounds","Rounds",1,3,1,1),
        ):
            box=QSpinBox()
            box.setRange(low,high)
            box.setSingleStep(step)
            box.setValue(initial)
            box.valueChanged.connect(self._profile_changed)
            self.motion_inputs[key]=box
            motion_form.addRow(label,box)
        motion_form.addRow(QLabel("Interpolation period: 2 ms (500 Hz)"))
        modes.addRow(self.motion_group)
        self.profile_note = QLabel("Select a mode, prepare it, then start the regression profile.")
        self.prepare_button = QPushButton("Prepare")
        self.start_button = QPushButton("Start")
        self.stop_button = QPushButton("Stop")
        self.prepare_button.clicked.connect(self.prepare_requested.emit)
        self.start_button.clicked.connect(self.start_requested.emit)
        self.stop_button.clicked.connect(self.stop_requested.emit)
        modes.addRow(self.prepare_button, self.start_button)
        modes.addRow(self.stop_button)
        self.test_status = QLabel("Idle")
        self.test_status.setWordWrap(True)
        modes.addRow("Test status", self.test_status)
        self.profile_note.setWordWrap(True)
        modes.addRow(self.profile_note)
        self.mode.currentIndexChanged.connect(self._profile_changed)
        self._profile_changed()
        body.addWidget(test)
        body.addStretch()

    def settings(self):
        return MotorSettings(**{key: box.currentData() for key, box in self.inputs.items()})

    def _settings_changed(self, *_):
        if hasattr(self, "status"):
            self._dirty = True
            self.status.setText("Settings changed; initialize again to apply.")
            self._buttons()
            self.settings_changed.emit()

    def settling_settings(self):
        return SettlingSettings(**{k: box.value() for k, box in self.settling_inputs.items()})

    def prepare_args(self):
        mode = self.mode.currentData()
        if mode == 3:
            return (mode, self.settling_settings())
        if mode == 7:
            return (mode, self.motion_profile())
        return (mode,)

    def motion_profile(self):
        return MotionProfile(**{k:box.value() for k,box in self.motion_inputs.items()})

    def mark_prepared(self, result):
        if result.state == 2:
            self._prepared_settling = self.settling_settings() if result.mode == 3 else None
        self._buttons()

    def _settling_changed(self, *_):
        if hasattr(self, "start_button"):
            self._buttons()

    def _profile_changed(self, *_):
        self.profile.setText(PROFILES[self.mode.currentData()])
        self.settling_group.setVisible(self.mode.currentData()==3)
        m7=self.mode.currentData()==7
        self.motion_group.setVisible(m7)
        self.prepare_button.setText("Timing Test" if m7 else "Prepare")
        if m7:
            p=self.motion_profile()
            self.profile.setText(f"Smoothstep: ±{p.amplitude} counts; {p.duration_ms/1000:g} s; "
                                 f"{p.duration_ms//2} cycles")
        self.profile_note.setText("MCU timing test only. Motor remains disabled; live PDO execution not integrated." if m7 else "Prepare, then start the regression profile.")
        self._buttons()

    def set_context(self, node, enabled):
        self._node = node
        self.node_label.setText(str(node) if node is not None else "Detect motor first")
        self._available = enabled
        self._buttons()

    def _buttons(self):
        running = self._state in (3,4)
        ready = self._available and self._node is not None and not running
        self.initialize_button.setEnabled(ready)
        self.mode.setEnabled(self._available and not running)
        for box in self.inputs.values():
            box.setEnabled(self._available and not running)
        profile=self.motion_profile()
        timing_input_valid = (self.mode.currentData()!=7 or
                              (profile.leg_ms%2==0 and profile.hold_ms%2==0))
        self.prepare_button.setEnabled(ready and not self._dirty and self._state in (1,2,5,7)
                                       and self.mode.currentData() in (1,3,7)
                                       and timing_input_valid)
        self.settling_group.setEnabled(ready)
        self.motion_group.setEnabled(ready)
        settling_matches = (self.mode.currentData()!=3 or
                            self._prepared_settling==self.settling_settings())
        self.start_button.setEnabled(ready and not self._dirty and self._state==2
                                     and self._prepared_mode==self.mode.currentData()
                                     and self.mode.currentData() in (1,3)
                                     and settling_matches)
        self.stop_button.setEnabled(self._available and self._state in (2,3))

    def show_mode_state(self, r):
        self._state = r.state
        self._prepared_mode = r.mode
        self.heartbeat_label.setText("Active (100 ms nominal)" if r.state not in (0,6) else "Inactive")
        names = ("Inactive","Initialized","Prepared","Running","Stopping","Complete","Fault","Stopped")
        pos = r.position if r.position < 2**31 else r.position - 2**32
        vel = r.velocity if r.velocity < 32768 else r.velocity - 65536
        self.test_status.setText(f"{names[r.state]} | {r.step}/{r.total} | Position {pos} | "
                                 f"Velocity {vel} raw | SW 0x{r.statusword:04X} | {r.reason}")
        if r.state in (0,6):
            self._dirty = True
        self._buttons()

    def clear(self):
        for value in self.values.values():
            value.setText("—")
        self.status.setText("Not initialized")
        self._state=0
        self._prepared_settling=None
        self._dirty=True
        self.heartbeat_label.setText("Inactive")
        self.test_status.setText("Idle")
        self._buttons()

    def show_initialization(self, r):
        self.node_label.setText(str(r.node))
        for key, label in self.values.items():
            value = getattr(r, key)
            if key == "consumer":
                text = f"{(value >> 16) & 0xff} / {value & 0xffff}" if value else "Disabled (0)"
            elif key == "voltage":
                text = f"{value / 327:.2f} V ({value})"
            elif key in ("cw", "sw", "pwm", "alarm", "nmt", "cache", "velocity"):
                text = f"0x{value:04X}"
            elif key in ("position", "velocity_target"):
                text = str(value if value < 2**31 else value - 2**32)
            else:
                text = str(value)
            label.setText(text)
        self._state=1
        self._dirty=False
        self.heartbeat_label.setText("Active (100 ms nominal)")
        self.status.setText("Common settings verified; drive disabled.")
        self._buttons()
