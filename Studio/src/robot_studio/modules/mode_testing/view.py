"""Mode Testing page: isolated initialization and regression profile preview."""
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QFormLayout, QGroupBox, QLabel,
    QPushButton, QComboBox, QScrollArea,
)


# Source: hardware/motor-regression 8839bff, DMODE1/3/7.
# These are historical candidate profiles, not user-adjustable demands.
PROFILES = {
    1: "Position: 131072-count steps; 100 profile speed; 1000 acceleration (raw); "
       "2 absolute rounds and 2 relative moves (10 moves).",
    3: "Velocity: 30/50 raw demands; 100 acceleration (raw); "
       "3 bidirectional rounds plus live speed changes (9 moves, 7 zero stops).",
    7: "Interpolation: 16384-count amplitude; 2 ms period; 2 s legs; "
       "0.5 s holds; 4500 cycles / 9 s per block. Rounds are joint-specific.",
}


class ModeTestingView(QWidget):
    initialize_requested = Signal()

    def __init__(self):
        super().__init__()
        self._node = None
        layout = QVBoxLayout(self)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        body = QVBoxLayout(content)
        scroll.setWidget(content)
        layout.addWidget(scroll)

        config = QGroupBox("Motor Configuration")
        form = QFormLayout(config)
        self.node_label = QLabel("Detect motor first")
        form.addRow("Detected node", self.node_label)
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
        note = QLabel("Initialization audits the drive and verifies disable. "
                      "Mode-specific parameter writes belong to Prepare; no motor enable.")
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
        self.profile_note = QLabel("Profile preview only. Prepare, Start and Stop "
                                    "are not available until the mode executor is integrated.")
        self.profile_note.setWordWrap(True)
        modes.addRow(self.profile_note)
        self.mode.currentIndexChanged.connect(self._profile_changed)
        self._profile_changed()
        body.addWidget(test)
        body.addStretch()

    def _profile_changed(self, *_):
        self.profile.setText(PROFILES[self.mode.currentData()])

    def set_context(self, node, enabled):
        self._node = node
        self.node_label.setText(str(node) if node is not None else "Detect motor first")
        self.initialize_button.setEnabled(enabled and node is not None)
        self.mode.setEnabled(enabled)

    def clear(self):
        for value in self.values.values():
            value.setText("—")
        self.status.setText("Not initialized")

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
        self.status.setText("Initialization complete: disabled registers verified "
                            f"({r.disable_writes} disable download). "
                            "Snapshot only; no motion authorization.")
