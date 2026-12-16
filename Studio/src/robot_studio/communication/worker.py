"""Qt worker: all serial operations execute in one background thread."""

from PySide6.QtCore import QObject, Signal, Slot

from .serial_transport import SerialTransport
from ..modules.motor_testing.service import MotorService
from .protocol import DeviceError


class Worker(QObject):
    completed = Signal(str, object)
    failed = Signal(str, str, bool)
    log = Signal(str)

    def __init__(self):
        super().__init__()
        self._transport = None
        self._service = None

    @Slot()
    def shutdown(self):
        transport, self._transport = self._transport, None
        self._service = None
        if transport is not None:
            transport.close()

    @Slot(str, str)
    def execute(self, action, port):
        try:
            if action == "connect":
                self.shutdown()
                self._transport = SerialTransport(port)
                self._service = MotorService(self._transport, self.log.emit)
                self._service.handshake()
                result = None
            elif action == "disconnect":
                self.shutdown()
                result = None
            elif action == "detect" and self._service is not None:
                result = self._service.detect()
            else:
                raise RuntimeError("Not connected or invalid action")
        except DeviceError as exc:
            self.failed.emit(action, str(exc), self._service is not None)
            return
        except Exception as exc:
            try:
                self.shutdown()
            except Exception as close_error:
                self.log.emit(str(close_error))
            self.failed.emit(action, str(exc), False)
            return
        self.completed.emit(action, result)
