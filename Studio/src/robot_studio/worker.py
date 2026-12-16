"""Application coordinator; queued Qt slots and a single serial owner."""
import time

from PySide6.QtCore import QObject, QTimer, Signal, Slot
from .communication.connection import Connection
from .communication.protocol import (
    DeviceError, recover_command, parse_recovery,
    fault_disable_command, parse_fault_disabled,
)
from .modules.motor_testing.service import MotorService
from .modules.mode_testing.service import ModeTestingService


class Worker(QObject):
    completed = Signal(str, object)
    failed = Signal(str, str, bool)
    log = Signal(str)
    mode_status = Signal(object)

    def __init__(self):
        super().__init__()
        self._connection = Connection(self.log.emit)
        self._motor = MotorService(self._connection)
        self._modes = ModeTestingService(self._connection)
        self._timer = None
        self._action = None
        self._mode_session = False
        self._queued = None
        self._next_status = 0.0

    @Slot()
    def start_monitor(self):
        self._timer = QTimer(self)
        self._timer.setInterval(10)
        self._timer.timeout.connect(self._poll)
        self._timer.start()

    def _failure(self, action, exc):
        self._action = None
        queued, self._queued = self._queued, None
        if not isinstance(exc, DeviceError):
            self._mode_session = False
            try:
                self._connection.close()
            except Exception as close_error:
                self.log.emit(str(close_error))
        elif action not in ("mode_prepare", "mode_start", "mode_stop"):
            self._mode_session = False
        self.failed.emit(queued[0] if queued else action, str(exc), self._connection.connected)

    @Slot()
    def _poll(self):
        try:
            completion = self._connection.poll()
            if completion is not None:
                action, self._action = self._action, None
                if action is None:
                    raise RuntimeError("Response without an active operation")
                if action == "initialize_motor":
                    self._mode_session = True
                    self._next_status = 0.0
                if action == "mode_status":
                    self.mode_status.emit(completion.value)
                    self._mode_session = (completion.value.state not in (0, 6) or
                                          completion.value.reason=="RECOVERABLE_TIMING_FAULT")
                elif action and action.startswith("mode_"):
                    self._mode_session = (completion.value.state not in (0,6) or
                                          completion.value.reason=="RECOVERABLE_TIMING_FAULT")
                    self.completed.emit(action, completion.value)
                elif action == "disconnect":
                    self._connection.close()
                    self._mode_session = False
                    self.completed.emit(action, None)
                else:
                    self.completed.emit(action, completion.value)
                if self._queued is not None:
                    queued, self._queued = self._queued, None
                    self.execute(*queued)
            elif (self._mode_session and not self._connection.pending and
                  self._action is None and time.monotonic() >= self._next_status):
                self._next_status = time.monotonic() + 0.25
                self._action = "mode_status"
                self._modes.operation("STATUS")
        except Exception as exc:
            self._failure(self._action or "connection", exc)

    @Slot()
    def shutdown(self):
        if self._timer is not None:
            self._timer.stop()
        self._action = None
        self._queued = None
        self._mode_session = False
        try:
            self._connection.close()
        except Exception as exc:
            self.log.emit(str(exc))

    @Slot(str, str, object)
    def execute(self, action, port, args):
        if self._action == "mode_status" and self._queued is None:
            self._queued = (action, port, args)
            return
        if self._action is not None or self._connection.pending:
            # The GUI must receive a terminal outcome for every submitted
            # operation. Do not silently leave its busy flag latched.
            self.failed.emit(action, "Another serial operation is pending", self._connection.connected)
            return
        self._action = action
        if action not in ("initialize_motor", "mode_prepare", "mode_start", "mode_stop", "disconnect"):
            self._mode_session = False
        try:
            if action == "connect":
                self._connection.connect(port)
            elif action == "disconnect":
                if self._mode_session:
                    self._modes.operation("END")
                    return
                self._connection.close()
                self._action = None
                self.completed.emit(action, None)
                return
            elif action == "recover_can":
                self._connection.request(recover_command, parse_recovery, 10)
            elif action == "fault_disable":
                self._connection.request(
                    lambda request_id: fault_disable_command(request_id, *args),
                    parse_fault_disabled, 45)
            elif action == "apply_node":
                self._motor.apply_node(*args)
            elif action == "save_node":
                self._motor.save_node(*args)
            elif action == "initialize_motor":
                self._modes.initialize(*args)
            elif action in ("mode_prepare", "mode_start", "mode_stop"):
                self._modes.operation(action[5:].upper(), *args)
            elif action == "detect":
                self._motor.detect()
            else:
                raise RuntimeError("Invalid action")
            if not self._connection.pending:
                raise RuntimeError("Operation did not start a request")
        except Exception as exc:
            self._failure(action, exc)
