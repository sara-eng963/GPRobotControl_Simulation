"""Single-owner serial session and non-blocking response lifecycle.

All methods run in the serial worker's thread. No receive loop monopolizes
the Qt event loop. Motor services retain the same request interface.
"""

from dataclasses import dataclass
import secrets
import time

from .protocol import DeviceError, ProtocolError, hello_command, parse_ready, ready_request_id
from .serial_transport import SerialTransport, available_ports


@dataclass(frozen=True)
class PendingRequest:
    request_id: int
    parser: object
    deadline: float
    connecting: bool = False


@dataclass(frozen=True)
class Completion:
    value: object


class Connection:
    def __init__(self, log):
        self.log = log
        self._transport = None
        self._port = None
        self._ready = False
        self._pending = None
        self._next_port_check = 0.0

    @property
    def connected(self):
        return self._ready

    @property
    def pending(self):
        return self._pending is not None

    def close(self):
        transport, self._transport = self._transport, None
        self._ready = False
        self._port = None
        self._pending = None
        if transport is not None:
            transport.close()

    def _check_line(self, line, connecting=False):
        if line.startswith("STUDIO_INIT_ERROR"):
            raise ProtocolError("MCU initialization failed")
        if line.startswith("STUDIO_LINK_FAULT,"):
            raise ProtocolError("MCU link fault: " + line)
        if line.startswith("STUDIO_READY,"):
            raise ProtocolError("Old Studio firmware; flash protocol v3")
        if line.startswith(("Guru Meditation", "assert failed:", "abort()")):
            raise ProtocolError("MCU fault: " + line)
        if not connecting and line.startswith(("STUDIO_BOOT,", "rst:")):
            raise ProtocolError("MCU reset: " + line)

    def _begin(self, command, parser, timeout, connecting=False):
        if self.pending:
            raise ProtocolError("A request is already pending")
        request_id = secrets.randbelow(0xFFFFFFFF) + 1
        message = command(request_id)
        self.log("> " + message)
        self._transport.send_line(message)
        self._pending = PendingRequest(
            request_id, parser, time.monotonic() + timeout, connecting)

    def connect(self, port):
        self.close()
        try:
            self._transport = SerialTransport(port)
            self._port = port
            self._next_port_check = time.monotonic() + 0.5
            self._begin(hello_command, parse_ready, 5, connecting=True)
        except Exception:
            self.close()
            raise

    def request(self, command, parser, timeout):
        if not self._ready:
            raise ProtocolError("Studio firmware handshake required")
        if self.pending:
            raise ProtocolError("A request is already pending")
        try:
            self._begin(command, parser, timeout)
        except Exception:
            self.close()
            raise

    def poll(self):
        """Bounded, non-blocking RX work; return Completion once per request.

        None means no completed request. A Completion may contain None (e.g.
        successful HELLO). Errors retain the previous session semantics.
        """
        if self._transport is None:
            return None
        try:
            now = time.monotonic()
            if now >= self._next_port_check:
                self._next_port_check = now + 0.5
                if self._port not in available_ports():
                    raise OSError("Serial device disconnected")
            if self._pending is not None and now >= self._pending.deadline:
                raise TimeoutError("Timed out waiting for ESP32")
            for _ in range(16):
                line = self._transport.poll_line()
                if line is None:
                    break
                self.log(line)
                pending = self._pending
                self._check_line(line, pending is not None and pending.connecting)
                if not line.startswith("STUDIO,"):
                    continue
                if pending is None:
                    raise ProtocolError("Unsolicited response while idle")
                if pending.connecting and ready_request_id(line) != pending.request_id:
                    self.log("Ignored stale READY response")
                    continue
                if time.monotonic() >= pending.deadline:
                    raise TimeoutError("Timed out waiting for ESP32")
                try:
                    value = pending.parser(line, pending.request_id)
                except DeviceError:
                    self._pending = None
                    if pending.connecting:
                        self.close()
                    raise
                self._pending = None
                if pending.connecting:
                    self._ready = True
                return Completion(value)
            return None
        except DeviceError:
            raise
        except Exception:
            self.close()
            raise
