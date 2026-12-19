"""Mode Testing page: isolated initialization and regression profile preview."""
from PySide6.QtCore import Signal
from ...communication.protocol import MotorSettings, SettlingSettings
from ...communication.supply_profile import SUPPLY_PROFILES, observed_supply_band
from .session import ModeSession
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
       "0.8 s holds; one round (4800 cycles / 9.6 s).",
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
        self._session = ModeSession()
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
            ("nominal_voltage", "Rated supply profile (V)", tuple(SUPPLY_PROFILES), 36),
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
                      "Fixed regression profiles for Modes 1, 3 and 7.")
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
        self.settling_group = QGroupBox("Settling settings")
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
            self._session.invalidate_preparation()
            self.status.setText("Common settings changed; initialize again to apply."
                                if self.settings() != self._session.verified_settings else
                                "Common settings match verified initialization.")
            self._buttons()
            self.settings_changed.emit()

    def settling_settings(self):
        return SettlingSettings(**{k: box.value() for k, box in self.settling_inputs.items()})

    def prepare_args(self):
        mode = self.mode.currentData()
        if mode in (1, 3):
            return (mode, self.settling_settings())
        return (mode,)

    def mark_prepared(self, result, submitted_args):
        self._session.prepared(result, submitted_args)
        self._buttons()

    def invalidate_preparation(self):
        self._session.invalidate_preparation()
        self._buttons()

    def common_settings_match(self):
        return self.settings() == self._session.verified_settings

    def _settling_changed(self, *_):
        if hasattr(self, "start_button"):
            self._buttons()

    def _profile_changed(self, *_):
        self.profile.setText(PROFILES[self.mode.currentData()])
        self.settling_group.setVisible(self.mode.currentData() in (1,3))
        self.settling_group.setTitle("Mode 1 settling (moves and final disable)" if self.mode.currentData()==1 else "Mode 3 final settling")
        m7=self.mode.currentData()==7
        self._profile_instruction = ("Prepare includes timing and PDO configuration; Start runs the regression."
                                     if m7 else "Prepare, then start the regression profile.")
        self._buttons()

    def set_context(self, node, enabled):
        self._node = node
        self.node_label.setText(str(node) if node is not None else "Detect motor first")
        self._available = enabled
        self._buttons()

    def _buttons(self):
        state = self._session.state
        running = state in (3,4)
        ready = self._available and self._node is not None and not running
        self.initialize_button.setEnabled(ready)
        self.mode.setEnabled(self._available and not running)
        for box in self.inputs.values():
            box.setEnabled(self._available and not running)
        self.settling_group.setEnabled(ready)
        settings, args = self.settings(), self.prepare_args()
        blocker = self._session.prepare_blocker(self._node, self._available, settings, args)
        self.prepare_button.setEnabled(blocker is None)
        self.prepare_button.setToolTip(blocker or "")
        can_start = self._session.can_start(self._node, self._available, settings, args)
        self.start_button.setEnabled(can_start)
        self.start_button.setToolTip("" if can_start else (blocker or "Prepare selected mode with current settling settings"))
        self.stop_button.setEnabled(self._available and state in (2,3))
        note = getattr(self, "_profile_instruction", "")
        if blocker and not running:
            note += " | Prepare unavailable: " + blocker
        elif state == 2 and not can_start:
            note += " | Prepare again to apply selected mode/settings."
        self.profile_note.setText(note)

    def show_mode_state(self, r):
        self._session.observe(r)
        self.heartbeat_label.setText("Active (100 ms nominal)" if
            r.state not in (0,6) or r.reason=="RECOVERABLE_TIMING_FAULT" else "Inactive")
        names = ("Inactive","Initialized","Prepared","Running","Stopping","Complete","Fault","Stopped")
        pos = r.position if r.position < 2**31 else r.position - 2**32
        vel = r.velocity if r.velocity < 32768 else r.velocity - 65536
        units = " cycles" if r.mode == 7 else ""
        self.test_status.setText(f"{names[r.state]} | {r.step}/{r.total}{units} | Position {pos} | "
                                 f"Velocity {vel} raw | SW 0x{r.statusword:04X} | {r.reason}")
        if r.state in (0,6):
            self.status.setText("Initialization no longer valid; requalify motor.")
        self._buttons()

    def clear(self):
        for value in self.values.values():
            value.setText("—")
        self.status.setText("Not initialized")
        self._session.reset()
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
        # Build from verified firmware readback, not mutable widget values.
        self._session.initialized(MotorSettings(
            r.producer, r.consumer & 0xffff, r.current_limit,
            r.profile_velocity, r.profile_acceleration, observed_supply_band(r.voltage)))
        self.heartbeat_label.setText("Active (100 ms nominal)")
        self.status.setText("Common settings verified; drive disabled.")
        self._buttons()
