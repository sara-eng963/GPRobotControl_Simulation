"""Versioned serial wire format; no Qt or serial dependencies."""

from dataclasses import dataclass
import re

VERSION = "3"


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
    save_flag: int = 0
    phase: int = 0


def _command(name, request_id):
    if not 1 <= request_id <= 0xFFFFFFFF:
        raise ProtocolError("Invalid request ID")
    return f"{name},{request_id}"


def hello_command(request_id):
    return _command("HELLO", request_id)


def detect_command(request_id):
    return _command("DETECT", request_id)


def recover_command(request_id):
    return _command("CAN_RECOVER", request_id)


def _node(value):
    if not isinstance(value, int) or not 1 <= value <= 126:
        raise ProtocolError("Invalid node ID")
    return value


def apply_node_command(request_id, expected, target):
    if _node(expected) == _node(target):
        raise ProtocolError("New address must differ")
    return f"{_command('APPLY_NODE', request_id)},{expected},{target}"


def save_node_command(request_id, target):
    return f"{_command('SAVE_NODE', request_id)},{_node(target)}"


def verify_node_command(request_id):
    return _command("VERIFY_NODE", request_id)


def ready_request_id(line):
    parts = line.split(",")
    if len(parts) != 4 or parts[:2] != ["STUDIO", VERSION] or parts[3] != "READY":
        raise ProtocolError("Invalid handshake response or unsupported version")
    request_id = _uint(parts[2], 0xFFFFFFFF)
    if not request_id:
        raise ProtocolError("Invalid handshake request ID")
    return request_id


def parse_ready(line, request_id):
    if ready_request_id(line) != request_id:
        raise ProtocolError("Handshake response mismatch")


def _response_parts(line, request_id):
    parts = line.split(",")
    if len(parts) < 4 or parts[:2] != ["STUDIO", VERSION]:
        raise ProtocolError("Invalid response header")
    if _uint(parts[2], 0xFFFFFFFF) != request_id:
        raise ProtocolError("Unexpected request ID")
    if parts[3] == "ERR":
        if len(parts) != 5 or not re.fullmatch(r"[A-Z0-9_]{1,64}", parts[4]):
            raise ProtocolError("Invalid error response")
        raise DeviceError(parts[4])
    return parts


def parse_recovery(line, request_id):
    if _response_parts(line, request_id)[3:] != ["RECOVERED"]:
        raise ProtocolError("Invalid CAN recovery response")


def parse_detection(line, request_id):
    parts = _response_parts(line, request_id)
    if parts[3] != "OK" or len(parts) != 12:
        raise ProtocolError("Invalid detection response")
    node, nmt, configured, cw, sw, mode, flag, phase = (
        _uint(value, limit)
        for value, limit in zip(parts[4:], (126, 127, 126, 65535, 65535, 255, 2, 3))
    )
    if not node or not configured or nmt not in (4, 5, 127) or (
        phase in (0, 3) and configured != node
    ) or (phase == 2 and flag != 2):
        raise ProtocolError("Node mismatch or invalid NMT state")
    return Detection(node, nmt, configured, cw, sw, mode, flag, phase)


def parse_applied(line, request_id, target):
    r = parse_detection(line, request_id)
    if r.phase != 1 or r.configured_node != target:
        raise ProtocolError("Address apply result mismatch")
    return r


def parse_saved(line, request_id, target):
    r = parse_detection(line, request_id)
    if r.phase != 2 or r.save_flag != 2 or r.configured_node != target:
        raise ProtocolError("Address save result mismatch")
    return r


def parse_verified(line, request_id):
    r = parse_detection(line, request_id)
    if r.phase != 3:
        raise ProtocolError("Address verification result mismatch")
    return r
