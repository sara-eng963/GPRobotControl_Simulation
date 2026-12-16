from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QLabel, QPushButton, QSpinBox,
)

from .decoder import detection_meanings


class MotorTestingView(QWidget):
    detect_requested = Signal()

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        self.labels = {}
        self.meanings = {}

        detection = QGroupBox("Motor Detection")
        form = QGridLayout(detection)
        self.detect_button = QPushButton("Detect Motor")
        self.detect_button.clicked.connect(self.detect_requested.emit)
        form.addWidget(self.detect_button, 0, 0, 1, 3)
        self._headers(form, 1)
        for row, (key, title) in enumerate((
            ("node", "Detected node ID"), ("nmt", "NMT state"),
            ("controlword", "Controlword (0x6040)"),
            ("statusword", "Statusword (0x6041)"),
            ("mode", "Mode request (0x6060)"),
        ), start=2):
            self._add_value(form, row, key, title)
        layout.addWidget(detection)

        config = QGroupBox("Node Configuration")
        config_form = QGridLayout(config)
        self._headers(config_form, 0)
        self._add_value(config_form, 1, "configured_node", "Configured node ID (0x2615)")
        row = QHBoxLayout()
        self.new_node = QSpinBox()
        self.new_node.setRange(1, 126)
        self.new_node.setEnabled(False)
        apply = QPushButton("Apply")
        apply.setEnabled(False)
        row.addWidget(self.new_node)
        row.addWidget(apply)
        config_form.addWidget(QLabel("New node ID"), 2, 0)
        config_form.addLayout(row, 2, 1, 1, 2)
        config_form.addWidget(QLabel("Read-only milestone: address changes disabled."), 3, 0, 1, 3)
        layout.addWidget(config)
        layout.addStretch()
        self.detect_button.setEnabled(False)

    def _headers(self, grid, row):
        for column, text in enumerate(("Parameter", "Value", "Meaning")):
            grid.addWidget(QLabel(text), row, column)
        grid.setColumnStretch(2, 1)

    def _add_value(self, grid, row, key, title):
        self.labels[key] = QLabel("—")
        self.meanings[key] = QLabel("—")
        self.meanings[key].setWordWrap(True)
        grid.addWidget(QLabel(title), row, 0)
        grid.addWidget(self.labels[key], row, 1)
        grid.addWidget(self.meanings[key], row, 2)

    def clear(self):
        for label in (*self.labels.values(), *self.meanings.values()):
            label.setText("—")

    def show_detection(self, result):
        values = {
            "node": str(result.node),
            "configured_node": str(result.configured_node),
            "nmt": f"0x{result.nmt:02X}",
            "controlword": f"0x{result.controlword:04X}",
            "statusword": f"0x{result.statusword:04X}",
            "mode": str(result.mode if result.mode < 128 else result.mode - 256),
        }
        meanings = detection_meanings(result)
        for key, value in values.items():
            self.labels[key].setText(value)
            self.meanings[key].setText(meanings[key])
