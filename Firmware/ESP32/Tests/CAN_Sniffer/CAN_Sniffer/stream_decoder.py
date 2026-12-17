"""Incremental CSN2 decoding and session logging; independent of the GUI."""
from capture import (MAGIC, HEADER, MAX_PAYLOAD, checksum, diagnostics,
                     events, parse_stats, classify)
import struct


class StreamDecoder:
    """Keep partial packets between serial reads; validate before emitting."""
    def __init__(self):
        self.buffer = bytearray()
        self.diag = diagnostics()
        self.last_seq = None

    def feed(self, chunk):
        self.buffer.extend(chunk)
        result = []
        pos = 0
        while True:
            start = self.buffer.find(MAGIC, pos)
            if start < 0:
                # Retain only a suffix that could begin the next magic.
                remaining = self.buffer[pos:]
                keep = max((n for n in range(1, len(MAGIC))
                            if remaining.endswith(MAGIC[:n])), default=0)
                self.diag["skipped_bytes"] += len(remaining) - keep
                pos = len(self.buffer) - keep
                break
            self.diag["skipped_bytes"] += start - pos
            pos = start
            if len(self.buffer) - start < HEADER.size:
                break
            _, version, kind, size, seq, expected = HEADER.unpack_from(
                self.buffer, start)
            if version != 2 or kind not in (1, 2) or size > MAX_PAYLOAD:
                self.diag["invalid_headers"] += 1
                pos += 1
                continue
            end = start + HEADER.size + size
            if end > len(self.buffer):
                break
            body = self.buffer[start + HEADER.size:end]
            actual = checksum(body, checksum(self.buffer[start + 4:start + 12]))
            if actual != expected:
                self.diag["bad_checksums"] += 1
                pos += 1
                continue
            if self.last_seq is not None:
                delta = (seq - self.last_seq) & 0xffffffff
                if 1 < delta < 0x80000000:
                    self.diag["missing_packets"] += delta - 1
                elif delta != 1:
                    self.diag["restarts_or_duplicates"] += 1
            self.last_seq = seq
            self.diag["valid_packets"] += 1
            pos = end
            try:
                if kind == 1:
                    result.extend(events(body))
                else:
                    us, stats = parse_stats(body)
                    result.append(("STAT", us, stats))
            except (ValueError, struct.error):
                self.diag["invalid_payloads"] += 1
        del self.buffer[:pos]
        return result

    def finish(self):
        self.diag["tail_bytes"] += len(self.buffer)
        self.buffer.clear()


def fields(values):
    return " ".join(f"{key}={value}" for key, value in values.items())


class SessionLog:
    def __init__(self, baud):
        self.decoder = StreamDecoder()
        self.baud = baud
        self.frames = 0
        self.errors = 0
        self.state_changes = 0
        self.first_stat = None
        self.last_stat = None
        self.first_stat_us = None
        self.last_stat_us = None
        self.stat_count = 0
        self.baud_mismatch = False

    def feed(self, chunk):
        lines = []
        for item in self.decoder.feed(chunk):
            kind, us, *data = item
            prefix = f"{us:012d} us"
            if kind == "F":
                cid, dlc, payload, flags = data
                self.frames += 1
                lines.append(f"{prefix}  {cid:03X}  DLC={dlc}  "
                             f"{payload.hex(' ').upper():23s}  flags={flags:X}  "
                             f"{classify(cid, flags)}")
            elif kind == "E":
                self.errors += 1
                lines.append(f"{prefix}  ERROR flags=0x{data[0]:X}")
            elif kind == "S":
                self.state_changes += 1
                lines.append(f"{prefix}  STATE {data[0]} -> {data[1]}")
            else:
                stats = data[0]
                self.stat_count += 1
                if self.first_stat is None:
                    self.first_stat = stats.copy()
                    self.first_stat_us = us
                self.last_stat = stats.copy()
                self.last_stat_us = us
                requested = stats.get("baud_requested")
                actual = stats.get("baud_actual")
                if requested is not None and (requested != self.baud or
                        abs(actual - self.baud) > self.baud * .02):
                    self.baud_mismatch = True
                lines.append(f"{prefix}  STAT {fields(stats)}")
        return lines

    def finish(self):
        self.decoder.finish()
        d = self.decoder.diag
        lines = [f"HOST {fields(d)} decoded_frames={self.frames} "
                 f"error_events={self.errors} state_events={self.state_changes}"]
        if self.first_stat is not None:
            lines.append(f"FIRST_STAT {self.first_stat_us} {fields(self.first_stat)}")
            lines.append(f"LAST_STAT {self.last_stat_us} {fields(self.last_stat)}")
        if self.stat_count < 2 or self.last_stat_us <= self.first_stat_us:
            lines.append("WARNING: insufficient monotonic STAT coverage.")
        else:
            for key in ("queue_drops", "read_fail", "uart_fail", "errors"):
                before, after = self.first_stat[key], self.last_stat[key]
                if before != after:
                    lines.append(f"WARNING: {key} changed {before} -> {after}.")
            if self.last_stat["queued"]:
                lines.append("WARNING: events still queued at last STAT.")
        if any(d[key] for key in ("invalid_headers", "bad_checksums",
                                 "missing_packets", "restarts_or_duplicates",
                                 "invalid_payloads")):
            lines.append("WARNING: incomplete or corrupt CSN2 stream.")
        if d["skipped_bytes"] or d["tail_bytes"]:
            lines.append("NOTICE: bytes outside complete packets; session boundaries "
                         "or serial corruption may be involved.")
        if self.baud_mismatch:
            lines.append("WARNING: selected baud disagrees with firmware STAT.")
        lines.append("NOTE: passive capture cannot establish physical ACK behavior "
                     "or prove that no bus frames were missed.")
        return lines
