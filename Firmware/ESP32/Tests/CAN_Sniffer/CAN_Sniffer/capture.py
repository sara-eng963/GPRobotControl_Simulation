"""Receive-only serial capture. No serial commands sent to the ESP32."""
import argparse
import csv
import time
from pathlib import Path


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


def main():
    import serial
    p = argparse.ArgumentParser()
    p.add_argument("port")
    p.add_argument("--seconds", type=float, default=90)
    p.add_argument("--out", default="avatar_capture")
    args = p.parse_args()
    if args.seconds <= 0:
        p.error("--seconds must be positive")
    base = Path(args.out)
    raw_path = base.with_suffix(".log")
    csv_path = base.with_suffix(".csv")
    s = serial.Serial(port=None, baudrate=115200, timeout=0.2)
    s.dtr = False
    s.rts = False
    s.port = args.port
    s.open()
    print(f"Capturing {args.port} at 115200 baud for {args.seconds:g}s. Ctrl+C stops.")
    print("Open the vendor software now. If no data appears, check wiring and reset only the isolated sniffer.")
    deadline = time.monotonic() + args.seconds
    frames = 0
    pending = bytearray()
    try:
        with raw_path.open("xb") as raw, csv_path.open("x", newline="", encoding="utf-8") as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(["esp_us", "can_id_hex", "dlc", "data_hex", "flags", "inferred_role"])
            while time.monotonic() < deadline:
                chunk = s.read(min(max(s.in_waiting, 1), 8192))
                if not chunk:
                    continue
                raw.write(chunk)
                pending.extend(chunk)
                lines = pending.split(b"\n")
                pending = bytearray(lines.pop())
                for line in lines:
                    text = line.decode("ascii", errors="replace").strip()
                    if text.startswith("F,"):
                        fields = text.split(",")
                        if len(fields) != 6:
                            continue
                        _, us, can_id, dlc, data, flags = fields
                        try:
                            role = classify(int(can_id, 16), int(flags))
                            int(us); int(dlc); bytes.fromhex(data)
                        except ValueError:
                            continue
                        writer.writerow([us, can_id, dlc, data, flags, role])
                        frames += 1
                    elif text.startswith(("STAT,", "SNIFFER_READY", "E,", "S,")):
                        if text.startswith(("STAT,", "SNIFFER_READY")):
                            print(text, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        s.close()
    print(f"Captured {frames} decoded frame rows. Files: {raw_path}, {csv_path}")


if __name__ == "__main__":
    main()

