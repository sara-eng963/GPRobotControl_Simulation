"""Offline classical CAN pulse screening; not a calibrated waveform instrument.

RMT channels are independent. End ISR timestamps are NOT shared SOF timestamps.
Only CRC-valid standard frames with an explicitly recorded ACK bit are reported.
"""
import argparse
from pathlib import Path

def crc15(bits):
    crc = 0
    for bit in bits:
        top = ((crc >> 14) & 1) ^ bit
        crc = (crc << 1) & 0x7fff
        if top:
            crc ^= 0x4599
    return crc

def number(bits):
    value = 0
    for b in bits:
        value = (value << 1) | b
    return value

def expand(words, ticks):
    bits, quality = [], []
    for w in words:
        for duration, level in ((w & 0x7fff, (w >> 15) & 1),
                                ((w >> 16) & 0x7fff, (w >> 31) & 1)):
            if duration == 0:
                return bits, quality
            width = duration / ticks
            count = round(width)
            if count == 0:
                # Do not erase glitches and then claim reliable bit reconstruction.
                bits.append(level)
                quality.append(False)
                continue
            bits.extend([level] * count)
            quality.extend([abs(width-count) <= 0.25] * count)
    return bits, quality

def parse_frame(bits, quality, start):
    i = start
    last, run = -1, 0
    plain = []
    def raw():
        nonlocal i
        if i >= len(bits) or not quality[i]:
            raise ValueError("missing or uncertain pulse")
        b = bits[i]
        i += 1
        return b
    def remove_stuff():
        nonlocal last, run
        if run == 5:
            b = raw()
            if b == last:
                raise ValueError("stuff error")
            last, run = b, 1
    def get():
        nonlocal last, run
        remove_stuff()
        b = raw()
        run = run+1 if b == last else 1
        last = b
        plain.append(b)
        return b
    for _ in range(19):
        get()
    if plain[0] != 0 or plain[12:15] != [0, 0, 0]:
        raise ValueError("not standard data frame")
    dlc = number(plain[15:19])
    if dlc > 8:
        raise ValueError("not classic data frame")
    for _ in range(dlc*8):
        get()
    body = plain.copy()
    for _ in range(15):
        get()
    if number(plain[-15:]) != crc15(body):
        raise ValueError("CRC mismatch")
    remove_stuff()
    if raw() != 1:
        raise ValueError("CRC delimiter")
    ack_index = i
    # RMT may omit the terminal long high level. Never invent an ACK bit.
    ack = raw() if i < len(bits) and quality[i] else None
    delim = bits[i] if ack is not None and i < len(bits) and quality[i] else None
    return number(body[1:12]), dlc, bytes(number(body[j:j+8]) for j in range(19,len(body),8)), ack, delim, ack_index-start

def frames(words, ticks):
    bits, quality = expand(words,ticks)
    for i, b in enumerate(bits):
        if b == 0 and (i == 0 or (i >= 3 and bits[i-3:i] == [1,1,1])):
            try:
                yield parse_frame(bits,quality,i)
            except ValueError:
                pass

def selftest():
    # Standard 606#4016100100000000, independently encode CRC/stuff then decode.
    body = [0] + [int(c) for c in f"{0x606:011b}"] + [0,0,0] + [1,0,0,0]
    body += [int(c) for b in bytes.fromhex("4016100100000000") for c in f"{b:08b}"]
    bits = body + [int(c) for c in f"{crc15(body):015b}"]
    stuffed = []
    run, last = 0, -1
    for b in bits:
        stuffed.append(b)
        run = run+1 if b == last else 1
        last = b
        if run == 5:
            last = 1-b
            stuffed.append(last)
            run = 1
    for ack in (0,1):
        wire = stuffed + [1,ack,1]+[1]*7
        pulses = []
        for bit in wire:
            if pulses and pulses[-1][1] == bit:
                pulses[-1] = (pulses[-1][0]+40,bit)
            else:
                pulses.append((40,bit))
        if len(pulses)%2:
            pulses.append((0,0))
        words = [d|(l<<15)|(e<<16)|(m<<31) for (d,l),(e,m) in zip(pulses[::2],pulses[1::2])]
        got = list(frames(words,40))
        assert any(f[:4] == (0x606,8,bytes.fromhex("4016100100000000"),ack) for f in got), got
    print("Synthetic dominant/recessive ACK tests passed.")

def main():
    p=argparse.ArgumentParser()
    p.add_argument("capture",type=Path,nargs="?")
    p.add_argument("--selftest",action="store_true")
    p.add_argument("--id",type=lambda v:int(v,16),default=0x606)
    p.add_argument("--hz",type=int,default=40000000)
    args=p.parse_args()
    if args.selftest:
        selftest()
    if not args.capture:
        if not args.selftest:
            p.error("capture path required")
        return
    seen={"TX":0,"RX":0}
    totals={"TX":0,"RX":0}
    for line in args.capture.open("rb"):
        if not line.startswith(b"PULSE,"):
            continue
        try:
            _,ch,seq,ts,n,*words=line.decode("ascii").strip().split(",")
            if ch not in seen or int(n)!=len(words):
                continue
            words=[int(w,16) for w in words]
            seen[ch]+=1
            if len(words)>=192:
                continue  # possible capacity truncation
            for ident,dlc,data,ack,delim,slot in frames(words,args.hz/1000000):
                if ident!=args.id:
                    continue
                totals[ch]+=1
                print(f"FRAME,{ch},burst={seq},end_isr_us={ts},id={ident:03X},dlc={dlc},data={data.hex().upper()},ack_bit={ack if ack is not None else 'UNOBSERVED'},ack_delim={delim},slot_bit={slot}")
        except (ValueError,UnicodeError):
            continue
    print(f"SUMMARY,bursts={seen},crc_valid_target_frames={totals}")
    print("ACK bit 0=dominant; 1=recessive. UNOBSERVED is not a missing ACK. Independent channels and possible blind intervals; do not pair by sequence number or treat this as wire-time proof.")

if __name__=="__main__":
    main()
