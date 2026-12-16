"""Byte transport. No command semantics or GUI dependencies."""

import time

import serial
from serial.tools import list_ports


def available_ports():
    return [port.device for port in list_ports.comports()]


class SerialTransport:
    def __init__(self, port):
        self._serial = serial.Serial(
            port=None, baudrate=115200, timeout=0.05, write_timeout=1,
            rtscts=False, dsrdtr=False,
        )
        self._serial.dtr = False
        self._serial.rts = False
        self._serial.port = port
        self._buffer = bytearray()
        self._serial.open()
        try:
            # Discard pre-connection bytes only; HELLO identifies a fresh reply.
            self._serial.reset_input_buffer()
        except Exception:
            self._serial.close()
            raise

    def close(self):
        self._serial.close()

    def send_line(self, line):
        if "\r" in line or "\n" in line:
            raise ValueError("Embedded line delimiter")
        data = (line + "\n").encode("ascii")
        if len(data) > 64:
            raise ValueError("Command exceeds 63 characters")
        if self._serial.write(data) != len(data):
            raise OSError("Incomplete serial write")

    def _take_line(self):
        split = self._buffer.find(b"\n")
        if split > 4096 or (split < 0 and len(self._buffer) > 4096):
            raise OSError(f"Serial line overflow (buffer={len(self._buffer)} bytes; "
                          f"prefix={bytes(self._buffer[:48])!r})")
        if split < 0:
            return None
        raw = bytes(self._buffer[:split])
        del self._buffer[:split + 1]
        return raw.rstrip(b"\r").decode("utf-8", errors="strict")

    def poll_line(self):
        """Consume at most one bounded chunk; do not wait for new bytes."""
        line = self._take_line()
        if line is not None:
            return line
        waiting = self._serial.in_waiting
        if waiting:
            self._buffer.extend(self._serial.read(min(256, waiting)))
        return self._take_line()

    def read_line(self, deadline):
        while time.monotonic() < deadline:
            line = self._take_line()
            if line is not None:
                return line
            self._buffer.extend(self._serial.read(
                min(256, self._serial.in_waiting or 1)))
        raise TimeoutError("Timed out waiting for ESP32")
