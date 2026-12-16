"""Versioned serial wire format; no Qt or serial dependencies."""

from dataclasses import dataclass
import re

READY = "STUDIO_READY,1"


class ProtocolError(ValueError):
    pass


class DeviceError(ProtocolError):
    pass


def _uint(value, limit):
    if not re.fullmatch(r"[0-9]{1,10}", value):
        raise ProtocolError("Invalid integer")
    number = int(value)
    if number > limit:
        raise ProtocolError("Integer outside permitted range")
    return number


@dataclass(frozen=True)
class Detection:
    node: int
    nmt: int
    configured_node: int
    controlword: int
    statusword: int
    mode: int


def detect_command(request_id):
    if not 1 <= request_id <= 0xFFFFFFFF:
        raise ProtocolError("Invalid request ID")
    return f"DETECT,{request_id}"


def parse_detection(line, request_id):
    parts = line.split(",")
    if len(parts) < 4 or parts[:2] != ["STUDIO", "1"]:
        raise ProtocolError("Invalid response header")
    if _uint(parts[2], 0xFFFFFFFF) != request_id:
        raise ProtocolError("Unexpected request ID")
    if parts[3] == "ERR":
        if len(parts) != 5 or not re.fullmatch(r"[A-Z0-9_]{1,64}", parts[4]):
            raise ProtocolError("Invalid error response")
        raise DeviceError(parts[4])
    if parts[3] != "OK" or len(parts) != 10:
        raise ProtocolError("Invalid detection response")
    node, nmt, configured, cw, sw, mode = (
        _uint(value, limit)
        for value, limit in zip(parts[4:], (126, 127, 126, 65535, 65535, 255))
    )
    if not node or configured != node or nmt not in (4, 5, 127):
        raise ProtocolError("Node mismatch or invalid NMT state")
    return Detection(node, nmt, configured, cw, sw, mode)
