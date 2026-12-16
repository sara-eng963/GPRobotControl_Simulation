"""Motor Testing operations, independent of Qt."""

import secrets
import time

from ...communication.protocol import READY, ProtocolError, detect_command, parse_detection


def _check_fault(line):
    if line.startswith(("Guru Meditation", "assert failed:", "abort()", "rst:")):
        raise ProtocolError("ESP32 reset or fault: " + line)
    if line.startswith("STUDIO_READY,") and line != READY:
        raise ProtocolError("Unsupported Studio firmware protocol")


class MotorService:
    def __init__(self, transport, log=lambda line: None):
        self.transport = transport
        self.log = log
        self._ready = False

    def handshake(self):
        deadline = time.monotonic() + 5
        while True:
            line = self.transport.read_line(deadline)
            self.log(line)
            # Boot logs may precede the first valid handshake.
            if line.startswith("STUDIO_READY,"):
                if line != READY:
                    raise ProtocolError("Unsupported Studio firmware protocol")
                self._ready = True
                return

    def detect(self):
        if not self._ready:
            raise ProtocolError("Studio firmware handshake required")
        request_id = secrets.randbelow(0xFFFFFFFF) + 1
        command = detect_command(request_id)
        self.log("> " + command)
        self.transport.send_line(command)
        deadline = time.monotonic() + 8
        while True:
            line = self.transport.read_line(deadline)
            self.log(line)
            _check_fault(line)
            if line.startswith("STUDIO,"):
                return parse_detection(line, request_id)
