from PySide6.QtCore import QThread, Signal
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QComboBox,
    QPushButton, QPlainTextEdit, QMessageBox,
)

from .communication.serial_transport import available_ports
from .worker import Worker
from .modules.motor_testing.view import MotorTestingView


class MainWindow(QMainWindow):
    request = Signal(str, str)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("GP Robot Studio")
        self.resize(900, 620)
        self._connected = False
        self._busy = False
        central = QWidget()
        layout = QVBoxLayout(central)
        layout.addWidget(QLabel("Motor Testing"))
        row = QHBoxLayout()
        self.ports = QComboBox()
        self.refresh = QPushButton("Refresh")
        self.connect_button = QPushButton("Connect")
        row.addWidget(QLabel("Serial port"))
        row.addWidget(self.ports, 1)
        row.addWidget(self.refresh)
        row.addWidget(self.connect_button)
        self.recover_button = QPushButton("Recover CAN")
        row.addWidget(self.recover_button)
        layout.addLayout(row)
        self.status = QLabel("Disconnected")
        layout.addWidget(self.status)
        self.view = MotorTestingView()
        layout.addWidget(self.view)
        layout.addWidget(QLabel("Activity log"))
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1000)
        layout.addWidget(self.log, 1)
        self.setCentralWidget(central)

        self.thread = QThread(self)
        self.worker = Worker()
        self.worker.moveToThread(self.thread)
        self.request.connect(self.worker.execute)
        self.worker.completed.connect(self._completed)
        self.worker.failed.connect(self._failed)
        self.worker.log.connect(self.log.appendPlainText)
        self.thread.started.connect(self.worker.start_monitor)
        self.thread.finished.connect(self.worker.shutdown)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.start()

        self.refresh.clicked.connect(self._refresh_ports)
        self.connect_button.clicked.connect(self._toggle_connection)
        self.recover_button.clicked.connect(self._recover_can)
        self.view.detect_requested.connect(lambda: self._start("detect"))
        self._refresh_ports()

    def _refresh_ports(self):
        selected = self.ports.currentText()
        self.ports.clear()
        try:
            self.ports.addItems(available_ports())
        except Exception as exc:
            self.status.setText(str(exc))
        index = self.ports.findText(selected)
        if index >= 0:
            self.ports.setCurrentIndex(index)
        self._controls()

    def _controls(self):
        self.ports.setEnabled(not self._connected and not self._busy)
        self.refresh.setEnabled(not self._connected and not self._busy)
        self.connect_button.setEnabled(not self._busy and (
            self._connected or self.ports.count() > 0))
        self.connect_button.setText("Disconnect" if self._connected else "Connect")
        self.view.detect_button.setEnabled(self._connected and not self._busy)
        self.recover_button.setEnabled(self._connected and not self._busy)

    def _toggle_connection(self):
        self._start("disconnect" if self._connected else "connect")

    def _recover_can(self):
        answer = QMessageBox.question(
            self, "Recover CAN transport",
            "Confirm that CAN wiring is restored, the actuator is secured "
            "and independent physical torque isolation is maintained. "
            "Recover the CAN controller only?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer == QMessageBox.StandardButton.Yes:
            self._start("recover_can")

    def _start(self, action):
        if self._busy:
            return
        self._busy = True
        self.view.clear()
        self.status.setText({"connect": "Connecting...", "disconnect": "Disconnecting...",
                             "detect": "Detecting motor...", "recover_can": "Recovering CAN..."}[action])
        self._controls()
        self.request.emit(action, self.ports.currentText())

    def _completed(self, action, result):
        self._busy = False
        if action == "connect":
            self._connected = True
            self.status.setText("Connected to Studio firmware v2")
        elif action == "disconnect":
            self._connected = False
            self.status.setText("Disconnected")
        elif action == "recover_can":
            self.status.setText("CAN transport qualified; detect motor separately")
        else:
            self.view.show_detection(result)
            self.status.setText("Detection complete")
        self._controls()

    def _failed(self, action, message, connected):
        self._busy = False
        self._connected = connected
        self.view.clear()
        self.status.setText("Error: " + message)
        self.log.appendPlainText("ERROR: " + message)
        self._controls()

    def closeEvent(self, event):
        if self._busy:
            self.status.setText("Operation in progress; close after completion.")
            event.ignore()
            return
        self.thread.quit()
        self.thread.wait()
        event.accept()
