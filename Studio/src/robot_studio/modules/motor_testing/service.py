"""Motor Testing operations, independent of Qt."""

import secrets
import time

from ...communication.protocol import (
    ProtocolError, hello_command, parse_ready, detect_command, parse_detection,
)


def _check_fault(line, connecting=False):
    if line.startswith("STUDIO_INIT_ERROR"):
        raise ProtocolError("MCU initialization failed")
    if line.startswith("STUDIO_READY,"):
        raise ProtocolError("Old Studio firmware; flash protocol v2")
    if not connecting and line.startswith((
        "STUDIO_BOOT,", "Guru Meditation", "assert failed:", "abort()", "rst:"
    )):
        raise ProtocolError("MCU reset or fault: " + line)


class MotorService:
    def __init__(self, transport, log=lambda line: None):
        self.transport = transport
        self.log = log
        self._ready = False

    def _exchange(self, command, request_id, parser, timeout, connecting=False):
        self.log("> " + command)
        self.transport.send_line(command)
        deadline = time.monotonic() + timeout
        while True:
            line = self.transport.read_line(deadline)
            self.log(line)
            _check_fault(line, connecting)
            if line.startswith("STUDIO,"):
                return parser(line, request_id)

    def handshake(self):
        self._ready = False
        request_id = secrets.randbelow(0xFFFFFFFF) + 1
        self._exchange(hello_command(request_id), request_id, parse_ready, 5,
                       connecting=True)
        self._ready = True

    def detect(self):
        if not self._ready:
            raise ProtocolError("Studio firmware handshake required")
        request_id = secrets.randbelow(0xFFFFFFFF) + 1
        return self._exchange(detect_command(request_id), request_id, parse_detection, 8)
