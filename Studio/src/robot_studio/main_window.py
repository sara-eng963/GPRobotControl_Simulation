from PySide6.QtCore import QThread, Signal, Qt
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QComboBox,
    QPushButton, QMessageBox, QTabWidget, QSplitter, QGroupBox, QSpinBox, QApplication,
)

from .communication.serial_transport import available_ports
from .worker import Worker
from .modules.motor_testing.view import MotorTestingView
from .modules.mode_testing.view import ModeTestingView
from .modules.activity_log.view import ActivityLogView


class MainWindow(QMainWindow):
    request = Signal(str, str, object)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("GP Robot Studio")
        self.resize(900, 620)
        self._connected = False
        self._busy = False
        self._active_action = None
        self._active_args = ()
        self._result = None
        self._mode_node = None
        self._motion_state = 0
        central = QWidget()
        layout = QVBoxLayout(central)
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
        self.fault_disable_button = QPushButton("Fault Disable")
        row.addWidget(self.fault_disable_button)
        layout.addLayout(row)
        self.status = QLabel("Disconnected")
        layout.addWidget(self.status)
        # Build-time transport configuration helper. Never claim a live
        # controller change: the flashed firmware remains authoritative.
        transport = QGroupBox("CAN Transport Configuration")
        transport_layout = QVBoxLayout(transport)
        transport_row = QHBoxLayout()
        self.transport_policy = QComboBox()
        for label, value in (("Strict — original backend", "STRICT"),
                             ("Native automatic retransmission", "NATIVE"),
                             ("Bounded driver retry request", "BOUNDED")):
            self.transport_policy.addItem(label, value)
        self.transport_retries = QSpinBox()
        self.transport_retries.setRange(1, 10)
        self.transport_retries.setValue(5)
        self.transport_copy = QPushButton("Copy build command")
        transport_row.addWidget(self.transport_policy, 1)
        transport_row.addWidget(QLabel("Requested retries"))
        transport_row.addWidget(self.transport_retries)
        transport_row.addWidget(self.transport_copy)
        transport_layout.addLayout(transport_row)
        self.transport_command = QLabel()
        self.transport_command.setWordWrap(True)
        self.transport_command.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        transport_layout.addWidget(self.transport_command)
        notice = QLabel("Build-time selection only. Disconnect, independently isolate torque, "
                        "build and flash before reconnecting. Active firmware policy is not changed here.")
        notice.setWordWrap(True)
        transport_layout.addWidget(notice)
        self.transport_policy.currentIndexChanged.connect(self._transport_preview)
        self.transport_retries.valueChanged.connect(self._transport_preview)
        self.transport_copy.clicked.connect(self._copy_transport_command)
        self._transport_preview()
        layout.addWidget(transport)
        self.view = MotorTestingView()
        self.mode_view = ModeTestingView()
        self.tabs = QTabWidget()
        self.tabs.addTab(self.view, "Motor Testing")
        self.tabs.addTab(self.mode_view, "Mode Testing")
        self.log = ActivityLogView()
        splitter = QSplitter(Qt.Orientation.Vertical)
        splitter.addWidget(self.tabs)
        splitter.addWidget(self.log)
        splitter.setStretchFactor(0, 2)
        splitter.setStretchFactor(1, 1)
        splitter.setChildrenCollapsible(False)
        layout.addWidget(splitter, 1)
        self.setCentralWidget(central)

        self.thread = QThread(self)
        self.worker = Worker()
        self.worker.moveToThread(self.thread)
        self.request.connect(self.worker.execute)
        self.worker.completed.connect(self._completed)
        self.worker.failed.connect(self._failed)
        self.worker.log.connect(self.log.capture)
        self.worker.mode_status.connect(self._mode_status)
        self.thread.started.connect(self.worker.start_monitor)
        self.thread.finished.connect(self.worker.shutdown)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.start()

        self.refresh.clicked.connect(self._refresh_ports)
        self.connect_button.clicked.connect(self._toggle_connection)
        self.recover_button.clicked.connect(self._recover_can)
        self.fault_disable_button.clicked.connect(self._fault_disable)
        self.view.detect_requested.connect(lambda: self._start("detect"))
        self.view.apply_requested.connect(self._apply_node)
        self.view.save_requested.connect(self._save_node)
        self.view.new_node.valueChanged.connect(self._controls)
        self.mode_view.initialize_requested.connect(self._initialize_motor)
        self.mode_view.prepare_requested.connect(lambda: self._start('mode_prepare',self.mode_view.prepare_args()))
        self.mode_view.start_requested.connect(lambda: self._start('mode_start'))
        self.mode_view.stop_requested.connect(lambda: self._start('mode_stop'))
        self.mode_view.settings_changed.connect(self._settings_changed)
        self._refresh_ports()

    def _transport_preview(self, *_):
        policy = self.transport_policy.currentData()
        bounded = policy == "BOUNDED"
        self.transport_retries.setEnabled(bounded and not self._connected and not self._busy)
        command = f"idf.py -C firmware -DSTUDIO_TWAI_POLICY={policy}"
        if bounded:
            command += f" -DSTUDIO_TWAI_MAX_RETRIES={self.transport_retries.value()}"
        self.transport_command.setText(command + " build")

    def _copy_transport_command(self):
        QApplication.clipboard().setText(self.transport_command.text())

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
        self.transport_policy.setEnabled(not self._connected and not self._busy)
        self.transport_copy.setEnabled(not self._connected and not self._busy)
        self._transport_preview()
        self.ports.setEnabled(not self._connected and not self._busy)
        self.refresh.setEnabled(not self._connected and not self._busy)
        moving = self._motion_state in (3,4)
        self.connect_button.setEnabled(not self._busy and not moving and (
            self._connected or self.ports.count() > 0))
        self.connect_button.setText("Disconnect" if self._connected else "Connect")
        self.view.detect_button.setEnabled(self._connected and not self._busy and not moving)
        self.recover_button.setEnabled(self._connected and not self._busy and not moving)
        ready = self._connected and not self._busy and not moving and self._result is not None
        self.fault_disable_button.setEnabled(bool(
            ready and self._result.phase in (0, 3) and self._result.nmt == 4))
        edit = ready and self._result.phase in (0, 3)
        self.view.new_node.setEnabled(bool(edit))
        self.view.apply_button.setEnabled(bool(edit and self.view.new_node.value() != self._result.configured_node))
        self.view.save_button.setEnabled(bool(ready and self._result.phase == 1))
        self.mode_view.set_context(self._mode_node,
                                   self._connected and not self._busy)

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

    def _fault_disable(self):
        if self._result is None or self._result.nmt != 4:
            return
        node = self._result.node
        if self._confirm("Fault disable",
            f"Node {node}: confirm the secured, unloaded actuator is continuously "
            "independently torque isolated, with rated supply and sole controller. "
            "Request terminal disable only? This does not clear retained targets "
            "or authorize motor restart."):
            self._start("fault_disable", (node,))

    def _confirm(self, title, message):
        return QMessageBox.question(
            self, title, message,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        ) == QMessageBox.StandardButton.Yes

    def _apply_node(self):
        if self._result is None or self._result.phase not in (0, 3):
            return
        target = self.view.new_node.value()
        if self._confirm("Apply node ID",
            "Confirm one secured, unloaded motor, independent physical torque "
            "isolation and a sole CAN controller. Apply the new address without saving?"):
            self._start("apply_node", (self._result.node, target))

    def _save_node(self):
        if self._result is None or self._result.phase != 1:
            return
        if self._confirm("Save motor parameters",
            "The save flag can persist ALL current motor parameters, not just the address. "
            "Confirm the same motor remains connected, torque isolation is maintained, "
            "and its current configuration is reviewed. Save now?"):
            self._start("save_node", (self._result.configured_node,))

    def _initialize_motor(self):
        if self._mode_node is None:
            return
        settings = self.mode_view.settings()
        if self._confirm("Initialize motor",
            f"Confirm the actuator nameplate matches the selected {settings.nominal_voltage} V profile. "
            "Confirm a single secured, unloaded motor with known cold, healthy disabled, "
            "or verified clean shutdown followed by heartbeat loss. For retained Mode 7, "
            "independent qualification of pending-demand clearance is required; matching "
            "PDO counts or register readbacks alone do not establish it. Confirm rated supply, "
            "sole controller and continuous independent physical torque isolation. "
            "Confirm pending-demand clearance and apply the temporary common configuration?"):
            self._start("initialize_motor", (self._mode_node, settings, True))

    def _settings_changed(self):
        self.status.setText("Common settings match verified initialization"
                            if self.mode_view.common_settings_match() else
                            "Common settings changed; initialize again to apply.")

    def _mode_status(self, result):
        # A poll queued before Detect/Initialize/Disconnect belongs to the
        # old session. Its result must not overwrite the new operation.
        if self._active_action and not self._active_action.startswith("mode_"):
            return
        self._motion_state = result.state
        self.mode_view.show_mode_state(result)
        self.log.observe_mode(result, self._mode_node)
        if result.state == 6:
            self.status.setText("Mode fault: " + result.reason +
                ("; initialize again" if result.reason.startswith("RECOVERABLE_TIMING_") else ""))
        elif result.state == 2:
            self.status.setText("Mode prepared; drive disabled")
        elif result.state in (3,4,5,7):
            self.status.setText({3:"Mode running",4:"Stopping motor",5:"Test complete; drive disabled",7:"Stopped; drive disabled"}[result.state])
        self._controls()

    def _start(self, action, args=()):
        if self._busy:
            return
        self._busy = True
        self._active_action, self._active_args = action, tuple(args)
        if action == "mode_prepare" or not action.startswith("mode_"):
            self.log.history.reset_mode()
        if action == "mode_prepare":
            self.mode_view.invalidate_preparation()
        if not action.startswith("mode_"):
            self._result = None
            self._mode_node = None
            self._motion_state = 0
            self.view.clear()
            self.mode_view.clear()
        self.status.setText({"connect": "Connecting...", "disconnect": "Disconnecting...",
                             "detect": "Detecting motor...", "recover_can": "Recovering CAN...",
                             "fault_disable": "Verifying fault disable...",
                             "apply_node": "Applying address...", "save_node": "Saving parameters...",
                             "initialize_motor": "Initializing motor...", "mode_prepare": "Preparing mode...",
                             "mode_start": "Starting mode...", "mode_stop": "Stopping mode..."}[action])
        if action == "mode_prepare" and args and args[0] == 7:
            self.status.setText("Preparing Mode 7...")
        detail = self.status.text()
        if action == "mode_prepare" and args:
            detail = f"Mode {args[0]} preparation"
            if len(args) > 1:
                s = args[1]
                detail += f" | settling {s.timeout_ms} ms, {s.samples} samples, {s.interval_ms} ms interval"
        elif action == "initialize_motor" and args:
            detail = f"Node {args[0]} initialization"
        self.log.append_event("INFO", "Request", detail)
        self._controls()
        self.request.emit(action, self.ports.currentText(), args)

    def _completed(self, action, result):
        if action != self._active_action:
            self.log.append_event("WARN", "Stale completion ignored", action)
            return
        submitted_args = self._active_args
        self._active_action, self._active_args = None, ()
        self._busy = False
        if action == "connect":
            self._connected = True
            self.status.setText("Connected to Studio firmware v3")
        elif action == "disconnect":
            self._connected = False
            self.status.setText("Disconnected")
        elif action == "recover_can":
            self.status.setText("CAN transport qualified; motor lock may remain; detect separately")
        elif action == "fault_disable":
            self.status.setText("Disable registers verified; pending-demand clearance unverified")
        elif action.startswith("mode_"):
            if action == "mode_prepare":
                self.mode_view.mark_prepared(result, submitted_args)
            self._mode_status(result)
        elif action == "initialize_motor":
            self._motion_state = 1
            self._mode_node = result.node
            self.status.setText("Common configuration verified; drive not enabled")
        else:
            self._result = result
            self._mode_node = result.node if result.phase in (0, 3) else None
            self.view.show_detection(result)
            self.status.setText({1: "Address applied; Save separately",
                                 2: "Saved; repower required",
                                 3: "New address verified"}.get(result.phase, "Detection complete"))
        if action == "initialize_motor":
            self.mode_view.show_initialization(result)
            self.log.append_event("PASS", "Motor initialized",
                f"Node {result.node} | NMT {result.nmt} | heartbeat {result.producer} ms | "
                f"consumer {result.consumer & 0xffff} ms | current limit {result.current_limit} raw | "
                f"CW 0x{result.cw:04X} | SW 0x{result.sw:04X} | SYNC {result.sync}")
        elif action in ("detect", "apply_node", "save_node"):
            self.log.append_event("PASS", self.status.text(),
                f"Node {result.node} | configured {result.configured_node} | NMT {result.nmt} | "
                f"mode {result.mode} | SW 0x{result.statusword:04X}")
        elif not action.startswith("mode_"):
            self.log.append_event("INFO", self.status.text())
        self._controls()
        if action == "save_node":
            QMessageBox.information(self, "Node address saved",
                "Safely repower the motor to activate the saved node ID. "
                "Keep the ESP32 running and maintain independent physical torque isolation. "
                "Then press Detect Motor to verify the change.")

    def _failed(self, action, message, connected):
        self._active_action, self._active_args = None, ()
        self._busy = False
        self._connected = connected
        if connected and action in ("mode_prepare", "mode_start", "mode_stop"):
            self.mode_view.invalidate_preparation()
            self.status.setText("Error: " + message)
            self.log.append_event("ERROR", action.replace("_", " ").capitalize(), message)
            self._controls()
            return
        self._motion_state = 0
        self._result = None
        self._mode_node = None
        self.view.clear()
        self.mode_view.clear()
        self.status.setText("Error: " + message)
        self.log.append_event("ERROR", action.replace("_", " ").capitalize(), message)
        self._controls()

    def closeEvent(self, event):
        if self._busy or self._motion_state in (3,4):
            self.status.setText("Operation in progress; stop the motor before closing.")
            event.ignore()
            return
        self.thread.quit()
        self.thread.wait()
        event.accept()
