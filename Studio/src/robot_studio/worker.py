"""Application coordinator; queued Qt slots and one serial owner."""

from PySide6.QtCore import QObject, QTimer, Signal, Slot

from .communication.connection import Connection
from .communication.protocol import DeviceError, recover_command, parse_recovery
from .modules.motor_testing.service import MotorService
from .modules.mode_testing.service import ModeTestingService


class Worker(QObject):
    completed = Signal(str, object)
    failed = Signal(str, str, bool)
    log = Signal(str)

    def __init__(self):
        super().__init__()
        self._connection = Connection(self.log.emit)
        self._motor = MotorService(self._connection)
        self._modes = ModeTestingService(self._connection)
        self._timer = None
        self._action = None

    @Slot()
    def start_monitor(self):
        # Timer is constructed, started and stopped in the worker thread.
        self._timer = QTimer(self)
        self._timer.setInterval(10)
        self._timer.timeout.connect(self._poll)
        self._timer.start()

    def _failure(self, action, exc):
        self._action = None
        if not isinstance(exc, DeviceError):
            try:
                self._connection.close()
            except Exception as close_error:
                self.log.emit(str(close_error))
        self.failed.emit(action, str(exc), self._connection.connected)

    @Slot()
    def _poll(self):
        try:
            completion = self._connection.poll()
            if completion is not None:
                action, self._action = self._action, None
                if action is None:
                    raise RuntimeError("Response without an active operation")
                self.completed.emit(action, completion.value)
        except Exception as exc:
            self._failure(self._action or "connection", exc)

    @Slot()
    def shutdown(self):
        if self._timer is not None:
            self._timer.stop()
        self._action = None
        try:
            self._connection.close()
        except Exception as exc:
            self.log.emit(str(exc))

    @Slot(str, str, object)
    def execute(self, action, port, args):
        if self._action is not None or self._connection.pending:
            # Keep the outstanding operation intact. The GUI admits one
            # ordinary request at a time; future motion START must ACK early.
            self.log.emit("Ignored concurrent ordinary operation: " + action)
            return
        self._action = action
        try:
            if action == "connect":
                self._connection.connect(port)
            elif action == "disconnect":
                self._connection.close()
                self._action = None
                self.completed.emit(action, None)
                return
            elif action == "recover_can":
                self._connection.request(recover_command, parse_recovery, 5)
            elif action == "apply_node":
                self._motor.apply_node(*args)
            elif action == "save_node":
                self._motor.save_node(*args)
            elif action == "initialize_motor":
                self._modes.initialize(*args)
            elif action == "detect":
                self._motor.detect()
            else:
                raise RuntimeError("Invalid action")
            if not self._connection.pending:
                raise RuntimeError("Operation did not start a request")
        except Exception as exc:
            self._failure(action, exc)
