"""CSN2 passive capture: save raw bytes first, decode after capture."""
import argparse
import csv
import struct
import time
from pathlib import Path

BAUD = 921_600
BAUD_CHOICES = (115200, 460800, 921600, 1000000, 1500000, 2000000)
MAGIC = b"CSN2"
HEADER = struct.Struct("<4sBBHII")
MAX_PAYLOAD = 10 + 128 * 17
KEYS = ("frames", "errors", "state_changes", "read_fail", "queue_drops",
        "exported_frames", "exported_events", "uart_fail", "queued")

def classify(can_id, flags):
    if flags & 1:
        return "extended/unknown"
    if can_id == 0:
        return "NMT (controller)"
    if can_id == 0x80:
        return "SYNC (usually controller)"
    if 0x601 <= can_id <= 0x67e:
        return "SDO request (controller -> motor)"
    if 0x581 <= can_id <= 0x5fe:
        return "SDO response (motor -> controller)"
    if can_id == 0x77f:
        return "controller heartbeat"
    if 0x701 <= can_id <= 0x77e:
        return "motor heartbeat"
    for base in (0x180, 0x280, 0x380, 0x480):
        if base < can_id <= base + 126:
            return "default TPDO (motor -> controller)"
    for base in (0x200, 0x300, 0x400, 0x500):
        if base < can_id <= base + 126:
            return "default RPDO (controller -> motor)"
    return "other/unknown"



def checksum(data, seed=2166136261):
    for b in data:
        seed = ((seed ^ b) * 16777619) & 0xffffffff
    return seed


def packets(raw, d):
    pos, last = 0, None
    while pos < len(raw):
        start = raw.find(MAGIC, pos)
        if start < 0:
            d["skipped_bytes"] += len(raw) - pos
            break
        d["skipped_bytes"] += start - pos
        if len(raw)-start < HEADER.size:
            d["tail_bytes"] += len(raw)-start
            break
        _, ver, kind, n, seq, h = HEADER.unpack_from(raw, start)
        end = start+HEADER.size+n
        if ver != 2 or kind not in (1, 2) or n > MAX_PAYLOAD:
            d["invalid_headers"] += 1
        elif end > len(raw):
            d["truncated_candidates"] += 1
        elif checksum(raw[start+HEADER.size:end], checksum(raw[start+4:start+12])) != h:
            d["bad_checksums"] += 1
        else:
            if last is not None:
                delta = (seq-last) & 0xffffffff
                if 1 < delta < 0x80000000:
                    d["missing_packets"] += delta-1
                elif delta != 1:
                    d["restarts_or_duplicates"] += 1
            last = seq
            d["valid_packets"] += 1
            pos = end
            yield kind, raw[start+HEADER.size:end]
            continue
        pos = start+1


def events(body):
    if len(body)<10:
        raise ValueError("short batch")
    base, count = struct.unpack_from("<QH", body)
    if not 1 <= count <= 128:
        raise ValueError("count")
    pos, result = 10, []
    for _ in range(count):
        delta, word, tag = struct.unpack_from("<IIB", body, pos)
        pos += 9
        if tag <= 15:
            flags, can_id = word >> 29, word & 0x1fffffff
            n = 0 if flags & 2 else min(tag, 8)
            if pos+n > len(body):
                raise ValueError("short data")
            result.append(("F", base+delta, can_id, tag, body[pos:pos+n], flags))
            pos += n
        elif tag == 16:
            result.append(("E", base+delta, word))
        elif tag == 32:
            result.append(("S", base+delta, word & 255, word >> 8))
        else:
            raise ValueError("tag")
    if pos != len(body):
        raise ValueError("trailing data")
    return result


def diagnostics():
    return dict.fromkeys(("valid_packets","invalid_headers","bad_checksums","missing_packets",
                       "restarts_or_duplicates","skipped_bytes","tail_bytes",
                       "truncated_candidates","invalid_payloads"),0)


def parse_stats(body):
    if len(body) == 44:
        us, *values = struct.unpack("<Q9I", body)
        return us, dict(zip(KEYS, values))
    us, *values = struct.unpack("<Q11I", body)
    return us, dict(zip(KEYS + ("baud_requested", "baud_actual"), values))


def probe_bytes(raw, baud):
    d = diagnostics()
    stats = []
    for kind, body in packets(raw, d):
        if kind == 2:
            try:
                stats.append(parse_stats(body))
            except struct.error:
                d["invalid_payloads"] += 1
        elif kind == 1:
            try:
                events(body)
            except (ValueError, struct.error):
                d["invalid_payloads"] += 1
    bad = any(d[k] for k in ("invalid_headers", "bad_checksums", "missing_packets",
                              "restarts_or_duplicates", "invalid_payloads"))
    good = (len(stats) >= 3 and not bad
            and all(b[0] > a[0] for a, b in zip(stats, stats[1:]))
            and all(v.get("baud_requested") == baud and
                    abs(v.get("baud_actual", 0) - baud) <= baud * .02
                    and v["state_changes"] >= 1 for _, v in stats[-3:]))
    return good, stats, d


def decode(source, csv_path, log_path):
    raw = source.read_bytes()
    d = diagnostics()
    frames = 0
    first = last = None
    with csv_path.open("x",newline="",encoding="utf-8") as out, log_path.open("x",encoding="utf-8") as log:
        writer = csv.writer(out)
        writer.writerow(["esp_us","can_id_hex","dlc","data_hex","flags","inferred_role"])
        for kind, body in packets(raw,d):
            try:
                if kind == 1:
                    for e in events(body):
                        if e[0] == "F":
                            _,us,cid,dlc,data,flags = e
                            writer.writerow([us,f"{cid:03X}",dlc,data.hex().upper(),flags,classify(cid,flags)])
                            frames += 1
                        else:
                            log.write(",".join(map(str,e))+"\n")
                else:
                    us,last = parse_stats(body)
                    if first is None:
                        first = last.copy()
                    log.write(f"STAT,{us},"+",".join(f"{k}={v}" for k,v in last.items())+"\n")
            except (ValueError,struct.error):
                d["invalid_payloads"] += 1
        log.write("HOST,"+",".join(f"{k}={v}" for k,v in d.items())+f",decoded_frames={frames}\n")
        if first is not None:
            log.write("FIRST_STAT,"+",".join(f"{k}={v}" for k,v in first.items())+"\n")
    print(f"Decoded {frames:,} CAN frames.")
    print("Host diagnostics:",d)
    print("First ESP32 stats:",first)
    print("Last ESP32 stats:",last)
    if not d["valid_packets"]:
        print("No valid binary packets. Check CSN2 firmware and USB-UART baud support.")
    if any(d[k] for k in ("invalid_headers","bad_checksums","missing_packets","restarts_or_duplicates","invalid_payloads")):
        print("WARNING: incomplete/corrupt serial stream.")
    if first is not None and last is not None and any(last[k] != first[k] for k in ("queue_drops","read_fail","uart_fail")):
        print("WARNING: firmware loss counters changed.")
    return frames


def main():
    p=argparse.ArgumentParser()
    p.add_argument("port",nargs="?")
    p.add_argument("--seconds",type=float,default=90)
    p.add_argument("--baud",type=int,choices=BAUD_CHOICES,default=BAUD)
    p.add_argument("--probe",action="store_true",help="Check serial integrity for 5 seconds without creating capture files")
    p.add_argument("--out",default="avatar_capture")
    p.add_argument("--decode",type=Path,help="Decode an existing binary capture")
    a=p.parse_args()
    if a.probe:
        if not a.port or a.decode:
            p.error("--probe requires a serial port and no --decode")
        import serial
        s=serial.Serial(port=None,baudrate=a.baud,timeout=0.1)
        s.dtr=False
        s.rts=False
        s.port=a.port
        raw=bytearray()
        try:
            s.open()
            print(f"Probing {a.port} at {a.baud} baud for 5 seconds.",flush=True)
            until=time.monotonic()+5
            while time.monotonic()<until:
                raw.extend(s.read(min(max(s.in_waiting,1),65536)))
        finally:
            s.close()
        good, stats, d = probe_bytes(bytes(raw),a.baud)
        print("Valid STAT packets:",len(stats))
        print("Last ESP32 stats:",stats[-1][1] if stats else None)
        print("Host diagnostics:",d)
        print("SERIAL_LINK_PASS" if good else "SERIAL_LINK_FAIL")
        raise SystemExit(0 if good else 1)
    base=Path(a.out)
    raw_path=a.decode or base.with_suffix(".bin")
    csv_path,log_path=base.with_suffix(".csv"),base.with_suffix(".log")
    for path in ([csv_path,log_path] if a.decode else [raw_path,csv_path,log_path]):
        if path.exists():
            p.error(f"Output exists: {path}; choose a new --out")
    if not a.decode:
        if not a.port or a.seconds<=0:
            p.error("Provide port and positive duration")
        import serial
        s=serial.Serial(port=None,baudrate=a.baud,timeout=0.1)
        s.dtr=False
        s.rts=False
        s.port=a.port
        total=0
        try:
            s.open()
            print(f"Capturing {a.port} at {a.baud} baud for {a.seconds:g}s. Ctrl+C stops.")
            print("Close vendor device several seconds before ending capture.")
            deadline=time.monotonic()+a.seconds
            report=time.monotonic()+1
            with raw_path.open("xb",buffering=256*1024) as f:
                while time.monotonic()<deadline:
                    chunk=s.read(min(max(s.in_waiting,1),65536))
                    if chunk:
                        f.write(chunk)
                        total+=len(chunk)
                    now=time.monotonic()
                    if now>=report:
                        print(f"Raw received: {total:,} bytes",flush=True)
                        report=now+1
        except KeyboardInterrupt:
            pass
        finally:
            s.close()
    decode(raw_path,csv_path,log_path)
    print(f"Files: {raw_path}, {csv_path}, {log_path}")


if __name__=="__main__":
    main()
