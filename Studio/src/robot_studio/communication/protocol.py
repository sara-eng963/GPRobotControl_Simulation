"""Versioned serial wire format; no Qt or serial dependencies."""

from dataclasses import dataclass
import re
from .supply_profile import SUPPLY_PROFILES, supply_matches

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


def fault_disable_command(request_id, node):
    return f"{_command('FAULT_DISABLE', request_id)},{_node(node)}"


def parse_fault_disabled(line, request_id):
    if _response_parts(line, request_id)[3:] != ["FAULT_DISABLED"]:
        raise ProtocolError("Invalid fault disable response")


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


@dataclass(frozen=True)
class Initialization:
    node: int
    nmt: int
    mode: int
    cw: int
    sw: int
    pwm: int
    alarm: int
    sync: int
    cache: int
    velocity_target: int
    position: int
    velocity: int
    current: int
    producer: int
    consumer: int
    current_limit: int
    voltage: int
    profile_velocity: int
    profile_acceleration: int
    disable_writes: int


@dataclass(frozen=True)
class MotorSettings:
    producer: int = 1000
    consumer_timeout: int = 2000
    current_limit: int = 3503
    profile_velocity: int = 100
    profile_acceleration: int = 1000
    nominal_voltage: int = 36

    def values(self):
        values = (self.producer, self.consumer_timeout, self.current_limit,
                  self.profile_velocity, self.profile_acceleration)
        allowed = ((100, 1000), (1000, 2000), (3503, 7003), (0, 100), (100, 1000))
        if (type(self.nominal_voltage) is not int or self.nominal_voltage not in SUPPLY_PROFILES or
                any(type(v) is not int or v not in choices for v, choices in zip(values, allowed))):
            raise ProtocolError("Unsupported initialization setting")
        return values


def initialize_command(request_id, node, settings, pending_clearance_confirmed=False):
    if type(pending_clearance_confirmed) is not bool:
        raise ProtocolError("Invalid pending-demand confirmation")
    command = ",".join((f"{_command('MOTOR_INIT', request_id)},{_node(node)}",
                        *(str(v) for v in settings.values())))
    if settings.nominal_voltage != 36:
        return command + f",{int(pending_clearance_confirmed)},{settings.nominal_voltage}"
    return command + ",1" if pending_clearance_confirmed else command


def parse_initialized(line, request_id, expected, settings):
    parts = _response_parts(line, request_id)
    if parts[3] != "INITIALIZED" or len(parts) != 24:
        raise ProtocolError("Invalid initialization response")
    limits = (126, 127, 255, 65535, 65535, 65535, 65535, 65535,
              0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 65535, 65535,
              65535, 0xFFFFFFFF, 65535, 65535, 0xFFFFFFFF, 0xFFFFFFFF, 1)
    r = Initialization(*(_uint(v, limit) for v, limit in zip(parts[4:], limits)))
    if (not r.node or r.node != expected or r.nmt not in (5, 127) or
            r.mode not in (1, 3, 7) or r.cw or r.pwm or r.alarm or
            r.sw not in (0x0414, 0x0434) or r.sync != 0 or r.velocity_target or
            r.velocity not in (0, 1, 65535) or r.current > 100 or
            r.producer not in (100, 1000) or
            r.consumer not in (0, 0x007F03E8, 0x007F07D0) or
            r.current_limit not in (3503, 7003) or
            not supply_matches(settings.nominal_voltage, r.voltage)):
        raise ProtocolError("Initialization readback not qualified")
    actual = (r.producer, r.consumer, r.current_limit, r.profile_velocity, r.profile_acceleration)
    producer, timeout, current, velocity, acceleration = settings.values()
    if actual != (producer, 0x007F0000 | timeout, current, velocity, acceleration):
        raise ProtocolError("Common configuration readback mismatch")
    return r


@dataclass(frozen=True)
class ModeState:
    state: int
    mode: int
    step: int
    total: int
    position: int
    velocity: int
    statusword: int
    reason: str


@dataclass(frozen=True)
class SettlingSettings:
    timeout_ms: int = 1200
    samples: int = 3
    interval_ms: int = 20

    def values(self):
        values = (self.timeout_ms, self.samples, self.interval_ms)
        if any(type(v) is not int or not lo <= v <= hi for v, (lo, hi) in
               zip(values, ((1200, 2400), (3, 8), (20, 100)))):
            raise ProtocolError("Unsupported settling setting")
        return values


def mode_command(request_id, operation, mode=None, settling=None):
    if operation not in ("PREPARE", "START", "STOP", "STATUS", "END"):
        raise ProtocolError("Invalid mode operation")
    command = _command("MODE_" + operation, request_id)
    if operation == "PREPARE":
        if mode not in (1, 3, 7):
            raise ProtocolError("Mode executor unavailable")
        if mode in (1, 3):
            if settling is None:
                raise ProtocolError("Settling settings required")
            return ",".join((f"{command},{mode}", *(str(v) for v in settling.values())))
        return f"{command},{mode}"
    return command


def parse_mode_state(line, request_id):
    p = _response_parts(line, request_id)
    if len(p) != 12 or p[3] != "MODE_STATE" or not re.fullmatch(r"[A-Z0-9_]{1,64}", p[11]):
        raise ProtocolError("Invalid mode status")
    values = tuple(_uint(v, limit) for v, limit in zip(
        p[4:11], (7, 7, 4500, 4500, 0xFFFFFFFF, 65535, 65535)))
    r = ModeState(*values, p[11])
    totals = {1:10, 3:16, 7:4500}
    if r.mode not in (0, 1, 3, 7) or r.step > r.total or (
        r.state in (2,3,4,5,7) and r.total != totals.get(r.mode)
    ):
        raise ProtocolError("Inconsistent mode status")
    return r

