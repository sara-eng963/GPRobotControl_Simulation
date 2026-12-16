from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QFormLayout, QGroupBox,
    QLabel, QPushButton, QSpinBox,
)


class MotorTestingView(QWidget):
    detect_requested = Signal()

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        detection = QGroupBox("Motor Detection")
        form = QFormLayout(detection)
        self.detect_button = QPushButton("Detect Motor")
        self.detect_button.clicked.connect(self.detect_requested.emit)
        form.addRow(self.detect_button)
        self.labels = {}
        for key, title in (
            ("node", "Detected node ID"), ("nmt", "NMT state"),
            ("controlword", "Controlword (0x6040)"),
            ("statusword", "Statusword (0x6041)"),
            ("mode", "Mode request (0x6060)"),
        ):
            self.labels[key] = QLabel("—")
            form.addRow(title, self.labels[key])
        layout.addWidget(detection)

        config = QGroupBox("Node Configuration")
        config_form = QFormLayout(config)
        self.labels["configured_node"] = QLabel("—")
        config_form.addRow("Configured node ID (0x2615)", self.labels["configured_node"])
        row = QHBoxLayout()
        self.new_node = QSpinBox()
        self.new_node.setRange(1, 126)
        self.new_node.setEnabled(False)
        apply = QPushButton("Apply")
        apply.setEnabled(False)
        row.addWidget(self.new_node)
        row.addWidget(apply)
        config_form.addRow("New node ID", row)
        config_form.addRow(QLabel("Read-only milestone: address changes disabled."))
        layout.addWidget(config)
        layout.addStretch()
        self.detect_button.setEnabled(False)

    def clear(self):
        for label in self.labels.values():
            label.setText("—")

    def show_detection(self, result):
        states = {4: "Stopped", 5: "Operational", 127: "Pre-operational"}
        values = {
            "node": str(result.node),
            "configured_node": str(result.configured_node),
            "nmt": f"{states[result.nmt]} (0x{result.nmt:02X})",
            "controlword": f"0x{result.controlword:04X}",
            "statusword": f"0x{result.statusword:04X}",
            "mode": str(result.mode if result.mode < 128 else result.mode - 256),
        }
        for key, value in values.items():
            self.labels[key].setText(value)
