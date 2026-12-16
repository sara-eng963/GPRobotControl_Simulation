"""Bounded activity history and validated mode milestones, independent of Qt."""
from collections import deque
from dataclasses import dataclass
from datetime import datetime


@dataclass(frozen=True)
class LogEntry:
    timestamp: str
    level: str
    title: str
    detail: str

    def matches(self, query):
        return query.casefold() in self.text().casefold()

    def text(self):
        return f"{self.timestamp}  {self.level}  {self.title}  {self.detail}"


class ActivityHistory:
    def __init__(self, event_limit=1000, raw_limit=20000):
        if event_limit < 1 or raw_limit < 1:
            raise ValueError("History limits must be positive")
        self.events = deque(maxlen=event_limit)
        self.raw = deque(maxlen=raw_limit)
        self.events_dropped = self.raw_dropped = 0
        self._last_mode = None

    @staticmethod
    def _stamp():
        return datetime.now().astimezone().isoformat(timespec="milliseconds")

    def event(self, level, title, detail="", timestamp=None):
        entry = LogEntry(timestamp or self._stamp(), level, title, detail)
        expired = self.events[0] if len(self.events) == self.events.maxlen else None
        self.events_dropped += int(expired is not None)
        self.events.append(entry)
        return entry, expired

    def capture(self, line):
        stamp = self._stamp()
        entry = LogEntry(stamp, "", "TX" if line.startswith("> ") else "Capture", line)
        expired = self.raw[0] if len(self.raw) == self.raw.maxlen else None
        self.raw_dropped += int(expired is not None)
        self.raw.append(entry)
        # Protocol responses are summarized ONLY by validated completion/status
        # callbacks. Routine status traffic remains in Raw, not Events.
        fields = line.split(",")
        prefix = fields[0]
        diagnostic = None
        if prefix == "MOTION_PREFLIGHT" and len(fields) > 1:
            diagnostic = ("PASS" if fields[1] == "PASS" else "ERROR", "Timing preflight")
        elif prefix == "MODE7_STREAM" and len(fields) > 1:
            diagnostic = ("INFO" if fields[1] in ("COMPLETE", "STOPPED") else "ERROR", "Mode 7 stream")
        elif prefix in ("MODE7_RELEASE_DETAIL", "MOTION_PREFLIGHT_RELEASE", "STUDIO_RT_CORES"):
            diagnostic = ("INFO", "Timing detail")
        elif prefix == "INIT_WATCHDOG_HEARTBEAT":
            diagnostic = ("INFO", "Watchdog heartbeat restored")
        elif prefix in ("INIT_ACK_RECOVERY", "TWAI_SDO_RECOVERY"):
            outcome = fields[1] if len(fields) > 1 else ""
            severity = "ERROR" if outcome in ("BLOCKED", "WRITE_BLOCKED") or (outcome == "END" and not any(field in ("result=INITIALIZED", "result=COMPLETE") for field in fields[2:])) else "INFO"
            diagnostic = (severity, "Initialization ACK recovery" if prefix == "INIT_ACK_RECOVERY" else "Isolated SDO recovery")
        elif prefix in ("TWAI_HEARTBEAT_RECOVERY", "CONTROLLER_HEARTBEAT_RECOVERY"):
            diagnostic = ("INFO" if len(fields)>1 and fields[1]=="COMPLETE" else "ERROR",
                          "Controller heartbeat recovery")
        elif prefix == "INIT_ENTRY":
            diagnostic = ("WARN", "Initialization entry rejected")
        elif prefix == "MODE_FAULT_DISABLE":
            diagnostic = ("WARN", "Fault disable readback")
        elif prefix == "MOTOR_LIFECYCLE":
            diagnostic = ("WARN", "Motor lifecycle")
        elif prefix in ("TWAI_FIRST_TX_FAULT", "TWAI_EPOCH_TX_FAULT", "TWAI_FIRST_BUS_ERROR"):
            diagnostic = ("ERROR", "TWAI first fault")
        elif prefix == "TWAI_LAST_TX":
            diagnostic = ("WARN" if "reason=NONE" not in line else "INFO", "TWAI transmission")
        elif prefix in ("TWAI_RX_DETAIL", "TWAI_ERROR_SUMMARY", "TWAI_STATE_DETAIL"):
            diagnostic = ("INFO", "TWAI diagnostics")
        elif prefix == "TWAI_DIAG_CONFIG":
            diagnostic = ("INFO", "TWAI build configuration")
        elif prefix == "TWAI_RECOVERY":
            diagnostic = ("INFO", "Transport requalified")
        elif prefix == "CAN_STATUS":
            diagnostic = ("INFO", "CAN diagnostics")
            values = dict(f.split("=", 1) for f in fields[1:] if "=" in f)
            if (values.get("state") != "ERROR_ACTIVE" or
                    any(values.get(k, "0") != "0" for k in ("tec", "rec", "bus_errors", "rx_drops")) or
                    values.get("tx_failure", "NONE") != "NONE"):
                diagnostic = ("WARN", "CAN diagnostics")
        elif line.startswith(("STUDIO_LINK_FAULT", "STUDIO_INIT_ERROR", "Guru Meditation", "assert failed:", "abort()", "rst:")):
            diagnostic = ("ERROR", "Firmware / link fault")
        elif prefix == "STUDIO_BOOT":
            diagnostic = ("INFO", "Firmware boot")
        event_change = None
        if diagnostic:
            event_change = self.event(*diagnostic, line, timestamp=stamp)
        return (entry, expired), event_change

    def reset_mode(self):
        self._last_mode = None

    def observe_mode(self, result, node=None):
        state, mode, step, total = result.state, result.mode, result.step, result.total
        # Keep each SDO move; reduce interpolation progress to 10% buckets.
        mark = (step * 10 // total if mode == 7 and total else step) if state == 3 else 0
        key = (node, state, mode, result.reason, mark)
        if key == self._last_mode:
            return None
        self._last_mode = key
        names = ("Session ended", "Initialized", "Prepared", "Running", "Stopping",
                 "Regression complete", "Fault", "Stopped")
        level = "ERROR" if state == 6 else "PASS" if state == 5 else "INFO"
        pos = result.position if result.position < 2**31 else result.position - 2**32
        vel = result.velocity if result.velocity < 32768 else result.velocity - 65536
        context = f"Node {node} | " if node is not None else ""
        context += f"Mode {mode} | " if mode else ""
        unit = " cycles" if mode == 7 else " steps"
        detail = (f"{context}{step}/{total}{unit} | position {pos} | "
                  f"velocity {vel} raw | SW 0x{result.statusword:04X}")
        if result.reason != "NONE":
            detail += f" | {result.reason}"
        if state == 3 and step == 0:
            detail += " | Start accepted; movement not yet verified"
        return self.event(level, names[state], detail)

    def raw_text(self):
        # This is the captured line history, not a binary wire trace.
        header = f"# Captured activity lines; older lines evicted: {self.raw_dropped}\n"
        return header + "".join(f"{entry.timestamp}  {entry.detail}\n" for entry in self.raw)
