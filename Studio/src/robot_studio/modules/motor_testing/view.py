from PySide6.QtCore import Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QLabel, QPushButton, QSpinBox,
)

from .decoder import detection_meanings


class MotorTestingView(QWidget):
    detect_requested = Signal()
    apply_requested = Signal()
    save_requested = Signal()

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
        self._add_value(config_form, 2, "save_flag", "Storage flag (0x2614)")
        row = QHBoxLayout()
        self.new_node = QSpinBox()
        self.new_node.setRange(1, 126)
        self.new_node.setEnabled(False)
        self.apply_button = QPushButton("Apply")
        self.save_button = QPushButton("Save")
        self.apply_button.clicked.connect(self.apply_requested.emit)
        self.save_button.clicked.connect(self.save_requested.emit)
        self.apply_button.setEnabled(False)
        self.save_button.setEnabled(False)
        row.addWidget(self.new_node)
        row.addWidget(self.apply_button)
        row.addWidget(self.save_button)
        config_form.addWidget(QLabel("New node ID"), 3, 0)
        config_form.addLayout(row, 3, 1, 1, 2)
        self.config_status = QLabel("Detect motor before configuration.")
        self.config_status.setWordWrap(True)
        config_form.addWidget(self.config_status, 4, 0, 1, 3)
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
        self.config_status.setText("Detect motor before configuration.")
        for label in (*self.labels.values(), *self.meanings.values()):
            label.setText("—")

    def show_detection(self, result):
        values = {
            "node": str(result.node),
            "save_flag": str(result.save_flag),
            "configured_node": str(result.configured_node),
            "nmt": f"0x{result.nmt:02X}",
            "controlword": f"0x{result.controlword:04X}",
            "statusword": f"0x{result.statusword:04X}",
            "mode": str(result.mode if result.mode < 128 else result.mode - 256),
        }
        meanings = detection_meanings(result)
        self.config_status.setText({0: "Address observed; saved address not independently verified.",
                                    1: "Applied and read back; not saved by Studio. Keep the same motor connected.",
                                    2: "Save completed; repower motor before verification.",
                                    3: "New address detected after observed communication interruption."}[result.phase])
        self.new_node.setValue(result.configured_node)
        for key, value in values.items():
            self.labels[key].setText(value)
            self.meanings[key].setText(meanings[key])
