"""Shared serial connection and request lifecycle; independent of Qt and motors."""

import secrets
import time

from .protocol import DeviceError, ProtocolError, hello_command, parse_ready, ready_request_id
from .serial_transport import SerialTransport, available_ports


class Connection:
    def __init__(self, log):
        self.log = log
        self._transport = None
        self._port = None
        self._ready = False

    @property
    def connected(self):
        return self._ready

    def close(self):
        transport, self._transport = self._transport, None
        self._ready = False
        self._port = None
        if transport is not None:
            transport.close()

    def _check_line(self, line, connecting=False):
        if line.startswith("STUDIO_INIT_ERROR"):
            raise ProtocolError("MCU initialization failed")
        if line.startswith("STUDIO_READY,"):
            raise ProtocolError("Old Studio firmware; flash protocol v3")
        if line.startswith(("Guru Meditation", "assert failed:", "abort()")):
            raise ProtocolError("MCU fault: " + line)
        if not connecting and line.startswith(("STUDIO_BOOT,", "rst:")):
            raise ProtocolError("MCU reset: " + line)

    def _exchange(self, command, parser, timeout, connecting=False):
        request_id = secrets.randbelow(0xFFFFFFFF) + 1
        message = command(request_id)
        self.log("> " + message)
        self._transport.send_line(message)
        deadline = time.monotonic() + timeout
        while True:
            line = self._transport.read_line(deadline)
            self.log(line)
            self._check_line(line, connecting)
            if not line.startswith("STUDIO,"):
                continue
            # Only fully validated, outdated READY replies may be skipped
            # during connection. Never relax motor-command correlation.
            if connecting and ready_request_id(line) != request_id:
                self.log("Ignored stale READY response")
                continue
            return parser(line, request_id)

    def connect(self, port):
        self.close()
        try:
            self._transport = SerialTransport(port)
            self._port = port
            self._exchange(hello_command, parse_ready, 5, connecting=True)
            self._ready = True
        except Exception:
            self.close()
            raise

    def request(self, command, parser, timeout):
        if not self._ready:
            raise ProtocolError("Studio firmware handshake required")
        try:
            return self._exchange(command, parser, timeout)
        except DeviceError:
            # A valid device error completes the request; serial is still open.
            raise
        except Exception:
            self.close()
            raise

    def supervise(self):
        """Passive idle check; no periodic requests or automatic reconnection."""
        if not self._ready:
            return
        try:
            if self._port not in available_ports():
                raise OSError("Serial device disconnected")
            # Bounded work so the worker can continue processing user actions.
            for _ in range(16):
                line = self._transport.poll_line()
                if line is None:
                    break
                self.log(line)
                self._check_line(line)
                if line.startswith("STUDIO,"):
                    raise ProtocolError("Unsolicited response while idle")
        except Exception:
            self.close()
            raise
