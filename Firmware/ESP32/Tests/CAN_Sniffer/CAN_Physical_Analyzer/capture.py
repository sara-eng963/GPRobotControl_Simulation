"""Record a selected serial interval. No automatic output filenames."""
import argparse
import time
from pathlib import Path
import serial

def main():
    p = argparse.ArgumentParser()
    p.add_argument("port")
    p.add_argument("--seconds", type=float, default=75)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if args.seconds <= 0:
        p.error("--seconds must be positive")
    ser = serial.Serial(port=None, baudrate=921600, timeout=0.1)
    ser.port = args.port
    ser.dtr = False
    ser.rts = False
    counts = {"TX": 0, "RX": 0}
    previous = {}
    gaps = 0
    malformed = 0
    buf = bytearray()
    try:
        ser.open()
        with args.out.open("xb") as out:
            print(f"CAPTURING {args.port} -> {args.out}; start the transmitter test now.", flush=True)
            start = time.monotonic()
            next_print = start
            while time.monotonic() - start < args.seconds:
                data = ser.read(min(65536, max(1, ser.in_waiting)))
                if data:
                    out.write(data)
                    buf.extend(data)
                    while (end := buf.find(b"\n")) >= 0:
                        line = bytes(buf[:end]).strip()
                        del buf[:end+1]
                        if line.startswith(b"PULSE,"):
                            try:
                                _, ch, seq, ts, count, *words = line.decode("ascii").split(",")
                                seq, ts, count = int(seq), int(ts), int(count)
                                if ch not in counts or not 0 < count <= 192 or len(words) != count:
                                    raise ValueError()
                                if any(len(w) != 8 or not 0 <= int(w, 16) <= 0xFFFFFFFF for w in words):
                                    raise ValueError()
                                if ch in previous and seq != previous[ch]+1:
                                    gaps += 1
                                previous[ch] = seq
                                counts[ch] += 1
                            except (ValueError, UnicodeError):
                                malformed += 1
                        elif line.startswith((b"STAT,", b"ANALYZER,")):
                            latest = line.decode("ascii", errors="replace")
                            print(latest, flush=True)
                    if len(buf) > 4096:
                        malformed += 1
                        buf.clear()
                if time.monotonic() >= next_print:
                    print(f"HOST,TX={counts['TX']},RX={counts['RX']},sequence_discontinuities={gaps},malformed={malformed}", flush=True)
                    next_print = time.monotonic()+5
            print(f"END,TX={counts['TX']},RX={counts['RX']},sequence_discontinuities={gaps},malformed={malformed},tail_bytes={len(buf)}")
    except KeyboardInterrupt:
        print("Stopped by operator; retained raw data.")
    finally:
        ser.close()

if __name__ == "__main__":
    main()
