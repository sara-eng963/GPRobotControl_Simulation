"""Decode a complete ESP-IDF monitor log into raw frames and aligned samples.
No hardware access; use only after a completed FULL_TRACE run. Python stdlib.
Usage: python tools/decode_capture.py logs/D12_run.txt logs/D12_run
"""
import argparse
import csv
from pathlib import Path


def decode(text):
    frames, motors, meta, counts = [], {}, {}, {}
    result = None
    for line in text.splitlines():
        parts = line.strip().split(',')
        if parts[0] == 'META':
            if meta:
                raise ValueError('multiple runs; save one run per file')
            meta = dict(v.split('=', 1) for v in parts[2:])
        elif parts[0] == 'MOTOR' and len(parts) == 7:
            motors[int(parts[1])] = (int(parts[2]), int(parts[3]), float(parts[4]), float(parts[5]))
        elif parts[0] == 'FRAME' and len(parts) == 8 and parts[1].isdigit():
            seq, cycle, us = map(int, parts[1:4])
            can_id, dlc = int(parts[5], 16), int(parts[6])
            data = bytes.fromhex(parts[7])
            if len(data) != dlc or dlc > 8:
                raise ValueError('invalid DLC')
            frames.append((seq, cycle, us, parts[4], can_id, dlc, data))
        elif parts[0] == 'COUNTS':
            counts = dict(v.split('=', 1) for v in parts[1:])
        elif parts[0] == 'RESULT':
            result = parts[2]
    if not meta or meta['trace'] != '1' or result != 'SOFTWARE_PASS':
        raise ValueError('complete successful full trace required; retain failed raw log separately')
    if counts.get('overflow') != '0' or int(counts.get('stored', -1)) != len(frames) or int(counts.get('records', -1)) != len(frames):
        raise ValueError('record counts do not reconcile')
    if [f[0] for f in frames] != list(range(1, len(frames)+1)):
        raise ValueError('record sequence gap')
    if len(motors) != int(meta['count']) or meta['cycles'] != meta['completed']:
        raise ValueError('incomplete run')
    groups = {}
    for f in frames:
        if 1 <= f[1] <= int(meta['cycles']):
            groups.setdefault(f[1], []).append(f)
    last = {n: (m[0], None) for n, m in motors.items()}
    samples = []
    last_fb = {}
    t0 = None
    for cycle in range(1, int(meta['cycles'])+1):
        group = groups.get(cycle, [])
        sync = [f for f in group if f[3]=='TX_DONE' and f[4]==0x80 and f[5]==0]
        releases = [f for f in group if f[3]=='RELEASE']
        if len(sync)!=1 or len(releases)!=1:
            raise ValueError(f'cycle {cycle}: missing/duplicate SYNC or release')
        sync_us=sync[0][2]
        if t0 is None: t0=releases[0][2]
        for n, (neutral, ref, cg, fg) in motors.items():
            tx=[f for f in group if f[3]=='TX_DONE' and f[4]==0x500+n and f[5]==4]
            rx=[f for f in group if f[3]=='RX' and f[4]==0x480+n and f[5]==6]
            if len(tx)!=1 or len(rx)!=1 or not tx[0][2]<=rx[0][2]<=sync_us:
                raise ValueError(f'cycle {cycle}, node {n}: invalid pre-SYNC sequence')
            cmd=int.from_bytes(tx[0][6], 'little', signed=True)
            pos=int.from_bytes(rx[0][6][:4], 'little', signed=True)
            status=int.from_bytes(rx[0][6][4:], 'little')
            applied, prior_sync=last[n]
            us=rx[0][2]
            if n in last_fb and us<=last_fb[n]: raise ValueError('nonmonotonic feedback')
            last_fb[n]=us
            samples.append([cycle,n,(us-t0)/1e6,tx[0][2],us,sync_us,prior_sync if prior_sync is not None else '',cmd,applied,pos,status,(applied-neutral)/cg if cg else '',(pos-ref)/fg if fg else '',1])
            last[n]=(cmd,sync_us)
    return frames, samples


def main():
    p=argparse.ArgumentParser();p.add_argument('log',type=Path);p.add_argument('prefix',type=Path);a=p.parse_args()
    frames,samples=decode(a.log.read_text(encoding='utf-8',errors='replace'))
    with open(str(a.prefix)+'_frames.csv','w',newline='') as f:
        w=csv.writer(f);w.writerow(['seq','cycle','t_us','event','can_id_hex','dlc','data_hex']);w.writerows([*r[:4],f'{r[4]:03X}',r[5],r[6].hex()] for r in frames)
    with open(str(a.prefix)+'_samples.csv','w',newline='') as f:
        w=csv.writer(f);w.writerow(['cycle','node','t_s','rpdo_done_us','feedback_us','sync_done_us','prior_sync_us','staged_command_raw','applied_command_raw','feedback_raw','statusword','applied_command_rad','actual_rad','valid']);w.writerows(samples)
    print(f'PASS: {len(frames)} records, {len(samples)} samples; prior SYNC command aligned to pre-SYNC feedback.')

if __name__=='__main__':main()
