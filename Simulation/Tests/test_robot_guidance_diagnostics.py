"""Real production unified runtime + SIL Kit motors; no graphical claim.

Sustained zero wrench, repeated LINE, MATLAB telemetry, then genuine input loss.
Evidence stays outside the tree when E061_EVIDENCE_DIR is supplied.
"""
import csv
import json
import os
from pathlib import Path
import re
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

registry, motors, controller = [str(Path(p).resolve()) for p in sys.argv[1:4]]
work = Path(tempfile.mkdtemp(prefix='e061-runtime-'))
if os.environ.get('E061_EVIDENCE_DIR'):
    work = Path(os.environ['E061_EVIDENCE_DIR'])
    work.mkdir(parents=True, exist_ok=True)
procs = []
logs = {}
stop = threading.Event()
send_error = []
sent = []
hold_seconds = float(os.environ.get('E061_STATIONARY_SECONDS', '6'))
assert hold_seconds>=6


def start(name, args, env=None):
    logs[name] = (work / (name+'.log')).open('w')
    proc = subprocess.Popen(args, cwd=work, env=env, stdout=logs[name], stderr=subprocess.STDOUT)
    procs.append(proc)


def sender():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            seq = 1
            while not stop.is_set():
                sock.sendto(struct.pack('!4I6f', 0x56465431, 1, seq, 1, *([0.]*6)), ('127.0.0.1', 5013))
                sent.append((time.monotonic(), seq))
                seq += 1
                stop.wait(.020)
    except BaseException as error:
        send_error.append(str(error))


def healthy():
    assert not send_error, send_error
    assert all(p.poll() is None for p in procs), 'participant exited'


def state(sock, wanted, timeout=30):
    end = time.monotonic()+timeout
    while time.monotonic()<end:
        healthy()
        try:
            pkt = sock.recv(400)
        except socket.timeout:
            continue
        if len(pkt)!=228:
            continue
        words = struct.unpack('!57I', pkt)
        assert words[3]!=11 or wanted==11, 'premature FAULT; inspect first-failure log'
        if words[3]==wanted:
            return words
    raise AssertionError(f'state {wanted} not reached')


thread = None
try:
    start('registry', [registry, '--listen-uri', 'silkit://localhost:8500'])
    time.sleep(.7)
    start('motors', [motors])
    time.sleep(1)
    env = {**os.environ, 'HAND_GUIDING_DRY_RUN':'1', 'HAND_GUIDING_SIM_MOTION':'1',
           'HAND_GUIDING_VIRTUAL_FT':'1', 'HAND_GUIDING_TRACE_FILE':str(work/'guidance.csv'),
           'SIM_TRACE_FILE':str(work/'states.csv'), 'SIM_FLASH_IMAGE':str(work/'nor.bin'),
           'MATLAB_IP':'127.0.0.1', 'HOST_TIMING_CSV':str(work/'timing.csv'),
           'SILKIT_REGISTRY_URI':'silkit://localhost:8500'}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as status, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as hmi, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as matlab:
        status.bind(('127.0.0.1', 5012)); status.settimeout(.2)
        matlab.bind(('127.0.0.1', 5005)); matlab.settimeout(2)
        start('controller', [controller], env)
        controller_proc = procs[-1]
        state(status, 2)
        thread = threading.Thread(target=sender)
        thread.start()
        time.sleep(.35)
        # Three real HMI selections, with healthy zero packets throughout.
        for seq in range(1, 4):
            hmi.sendto(struct.pack('!8I', 0x484D4933, 3, 1, seq, 0, 0, 0, 0), ('127.0.0.1', 5010))
            state(status, 3, 10)
            # Exercise real WSL descheduling while the independent healthy
            # UDP source keeps running. These are virtual motors only.
            os.kill(controller_proc.pid, signal.SIGSTOP)
            time.sleep(.020)
            os.kill(controller_proc.pid, signal.SIGCONT)
            until = time.monotonic()+hold_seconds/3
            acknowledged = False
            while time.monotonic()<until:
                words = state(status, 3, 1)
                acknowledged |= words[55]==seq
            assert acknowledged, f'LINE sequence {seq} was not received'
        telemetry = matlab.recv(400)
        assert len(telemetry)==228 and struct.unpack('!I', telemetry[:4])[0]==0x53544D33
        # Flush interval is the HMI's normal service, not a control-loop write.
        with (work/'guidance.csv').open(newline='') as stream:
            rows = list(csv.DictReader(stream))
        good = [r for r in rows if r['accepted']=='1' and r['valid']=='1']
        assert len(good)>=max(1500,int(hold_seconds*200)), f'only {len(good)} accepted cycles'
        assert all(int(b['time_us'])>int(a['time_us']) for a,b in zip(good,good[1:])), 'duplicate/reordered control timestamp'
        assert all(abs(float(r[k]))<1e-10 for r in good for k in ('fx','fy','fz','tx','ty','tz'))
        assert all(abs(float(r[f'q{i}'])-float(good[0][f'q{i}']))<1e-8 for r in good for i in range(1, 7))
        text = (work/'controller.log').read_text()
        assert '[E061 FIRST]' not in text
        with (work/'timing.csv').open(newline='') as stream:
            timing = list(csv.DictReader(stream))
        releases = [int(r['value']) for r in timing if r['source']=='host_release_gap_us' and int(r['value'])>0]
        misses = [int(r['value']) for r in timing if r['source']=='host_missed_periods']
        assert releases and min(releases)>=2000, 'host releases compensated with bursts'
        assert misses and max(misses)>0, 'missed host periods were not accounted'
        stop.set(); thread.join(2); assert not thread.is_alive()
        fault = state(status, 11, 8)
        assert fault[20]==0, 'Record available in FAULT'
        time.sleep(.25)
        text = (work/'controller.log').read_text()
        first = re.search(r'\[E061 FIRST\] (.*)', text)
        assert first and 'stage=observer' in first[1] and 'reason=virtual_ft_input_unavailable' in first[1], text[-9000:]
        assert 'dispatch_called=0' in first[1] and 'fault_posted=1' in first[1], first[1]
        assert int(re.search(r'successful_dispatches=(\d+)', first[1])[1])>=1500
        assert '[E061 INPUT BEFORE]' in text and 'enabled=1 latched=0 reason=none' in text
        age = float(re.search(r'last_input_age_ms=([\d.]+)', text)[1])
        assert 150<age<1000, f'mixed clock diagnostic remains: {age} ms'
        # Fresh packets and LINE must not clear the production fault/restart gate.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as retry:
            retry.sendto(struct.pack('!4I6f', 0x56465431, 1, sent[-1][1]+1, 1, *([0.]*6)), ('127.0.0.1', 5013))
        hmi.sendto(struct.pack('!8I', 0x484D4933, 3, 1, 4, 0, 0, 0, 0), ('127.0.0.1', 5010))
        # Observe the retry receipt and later status frames. Buffered FAULT
        # packets from before the retry cannot prove restart denial.
        retry_deadline = time.monotonic()+3
        after_retry = 0
        while time.monotonic()<retry_deadline and after_retry<3:
            healthy()
            try: pkt = status.recv(400)
            except socket.timeout: continue
            if len(pkt)!=228: continue
            words = struct.unpack('!57I', pkt)
            assert words[3]==11, 'FAULT cleared after fresh input/LINE retry'
            if words[55]==4: after_retry += 1
        assert after_retry==3, 'LINE retry was not received and observed in FAULT'
        gaps = [b[0]-a[0] for a,b in zip(sent, sent[1:])]
        result = {'accepted_zero_cycles':len(good), 'line_selections':3,
                  'stationary_seconds':hold_seconds, 'controlled_wsl_stops':3,
                  'minimum_host_release_gap_us':min(releases), 'missed_host_periods':max(misses),
                  'sender_max_gap_ms':1000*max(gaps), 'fault_diagnostic_age_ms':age,
                  'first_failure':first[1], 'manual_matlab_udp_5005':True}
        (work/'result.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result, indent=2))
        print('PASS integrated zero-wrench TEACHING, repeated LINE, genuine input loss, immutable audit and fault latch')
finally:
    stop.set()
    if thread: thread.join(2)
    for proc in reversed(procs):
        if proc.poll() is None: proc.terminate()
    for proc in reversed(procs):
        try: proc.wait(timeout=4)
        except subprocess.TimeoutExpired: proc.kill();proc.wait(timeout=2)
    for stream in logs.values(): stream.close()
    print('Runtime evidence:', work)
    if sys.exc_info()[0]:
        for name in logs:
            print(name, (work/(name+'.log')).read_text()[-9000:])
