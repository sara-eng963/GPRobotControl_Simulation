"""Application-level Qt coordinator; owns one serial connection."""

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

    @Slot()
    def start_monitor(self):
        self._timer = QTimer(self)
        self._timer.setInterval(500)
        self._timer.timeout.connect(self._supervise)
        self._timer.start()

    @Slot()
    def _supervise(self):
        try:
            self._connection.supervise()
        except Exception as exc:
            self.failed.emit("connection", str(exc), False)

    @Slot()
    def shutdown(self):
        if self._timer is not None:
            self._timer.stop()
        try:
            self._connection.close()
        except Exception as exc:
            self.log.emit(str(exc))

    @Slot(str, str, object)
    def execute(self, action, port, args):
        try:
            if action == "connect":
                self._connection.connect(port)
                result = None
            elif action == "disconnect":
                self._connection.close()
                result = None
            elif action == "recover_can":
                result = self._connection.request(recover_command, parse_recovery, 5)
            elif action == "apply_node":
                result = self._motor.apply_node(*args)
            elif action == "save_node":
                result = self._motor.save_node(*args)
            elif action == "initialize_motor":
                result = self._modes.initialize(*args)
            elif action == "detect":
                result = self._motor.detect()
            else:
                raise RuntimeError("Invalid action")
        except DeviceError as exc:
            self.failed.emit(action, str(exc), self._connection.connected)
            return
        except Exception as exc:
            try:
                self._connection.close()
            except Exception as close_error:
                self.log.emit(str(close_error))
            self.failed.emit(action, str(exc), False)
            return
        self.completed.emit(action, result)
