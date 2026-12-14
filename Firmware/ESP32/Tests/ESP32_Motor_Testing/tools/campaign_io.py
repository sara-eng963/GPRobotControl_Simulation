"""Shared firmware campaign transport. No implicit resets, retries or arming."""
import os
import re
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

FAULT_PREFIXES=("rst:","Guru Meditation","assert failed:","abort()")

class SerialSession:
    def __init__(self, port, log, raw=None):
        import serial
        self.log = log
        self.raw = raw
        self.strict_encoding = False
        self.buf = b""
        self.ser = serial.Serial(port=None, baudrate=115200, timeout=0.05,
                                 write_timeout=1, rtscts=False, dsrdtr=False)
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.port = port
        self.ser.open()

    def close(self):
        self.ser.close()

    def send(self, s):
        self.log.write("HOST_INPUT,"+s+"\n")
        self.log.flush()
        self.ser.write((s+"\n").encode("ascii"))
        self.ser.flush()

    def line(self, deadline, poll=None):
        while time.monotonic() < deadline:
            if poll is not None:
                poll()
            if b"\n" in self.buf:
                row,self.buf=self.buf.split(b"\n",1)
                try:
                    s=row.decode("utf-8").rstrip("\r")
                except UnicodeError as exc:
                    if self.strict_encoding:
                        raise RuntimeError("Malformed serial data after firmware handshake") from exc
                    s=row.decode("utf-8",errors="replace").rstrip("\r")
                if self.strict_encoding and "\x00" in s:
                    raise RuntimeError("NUL byte in serial evidence after firmware handshake")
                self.log.write(s+"\n")
                self.log.flush()
                if not s.startswith(("FRAME,", "TRACE,")):
                    print(s,flush=True)
                return s
            data=self.ser.read(min(4096,self.ser.in_waiting or 1))
            if self.raw is not None:
                self.raw.write(data)
            self.buf += data
            if len(self.buf)>65536:
                raise RuntimeError("Serial line overflow")
        raise TimeoutError("Expected firmware evidence did not arrive")

    def check_terminal(self, terminal):
        end=time.monotonic()+0.30
        try:
            while True:
                line=self.line(end)
                if line.startswith(FAULT_PREFIXES + (terminal,)):
                    raise RuntimeError("Controller fault or duplicate terminal record: "+line)
        except TimeoutError:
            pass
        if self.buf.strip():
            raise RuntimeError("Partial serial record after terminal evidence")

def build_and_flash(args, root, folder, image, *, fence=False):
    idf=os.environ.get("IDF_PATH")
    if not idf:
        raise RuntimeError("Run inside the ESP-IDF environment (IDF_PATH missing)")
    checkout=hashlib.sha256(str(root.resolve()).encode()).hexdigest()[:10]
    build=(args.build_dir or Path(tempfile.gettempdir())/("gp-dreg-"+checkout)).resolve()
    if build==root or build in root.parents or (os.name=="nt" and len(str(build))>90):
        raise RuntimeError("Use a short external build directory")
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("PySerial unavailable") from exc
    profile=getattr(args,"motion_profile_dir",None)
    cmd=[sys.executable,str(Path(idf)/"tools"/"idf.py"),"-B",str(build),
         f"-DTEST={image}",f"-DTEST_JOINT={args.joint}",f"-DTEST_NODE={args.node}",
         f"-DMOTION_PROFILE_DIR={profile or ''}",
         "-DTWAI_DIAG_SAMPLE_PERMILL=0","-DTWAI_DIAG_TX_FENCE=OFF",
         "-DD2D_TX_IDLE_FENCE="+("ON" if fence else "OFF"),"-p",args.port,"build","flash"]
    with (folder/(image+".build.log")).open("wb") as output:
        output.write((subprocess.list2cmdline(cmd)+"\n").encode())
        output.flush()
        subprocess.run(cmd,cwd=root,check=True,stdout=output,stderr=subprocess.STDOUT)
    description=json.loads((build/"project_description.json").read_text(encoding="utf-8"))
    binary=build/description["app_bin"]
    from regression_report import evidence_digest
    (folder/(image+".build.json")).write_text(json.dumps(
        {"image":image,"idf":idf,"idf_version":description.get("git_revision"),"build_dir":str(build),
         "binary_sha256":evidence_digest(binary),"command":cmd},indent=2)+"\n",encoding="utf-8")


def build_and_capture(args, root, folder, image, ready, key, terminal, *, fence=False, timeout=180, allow_stop=False,
                      reset_marker=None):
    """One image, exact identity handshake, one authorized selector, raw evidence."""
    if allow_stop and (os.name!="nt" or not sys.stdin.isatty()):
        raise RuntimeError("Motion requires an attended Windows console with the ordinary stop bridge")
    build_and_flash(args,root,folder,image,fence=fence)
    lines=[]
    with (folder/(image+".log")).open("w",encoding="utf-8",buffering=1) as log, \
            (folder/(image+".serial")).open("wb",buffering=0) as raw:
        bench=SerialSession(args.port,log,raw)
        try:
            end=time.monotonic()+30
            while True:
                line=bench.line(end)
                if line==ready:
                    break
                if line.startswith(image+"_BLOCKED,"):
                    raise RuntimeError(line)
                if line.startswith(("Guru Meditation","assert failed:","abort()")):
                    raise RuntimeError("Controller fault before dispatch")
                if "_READY," in line and line.startswith(("REG","DREG","PROD_")):
                    raise RuntimeError("Unexpected image or identity: "+line)
            bench.strict_encoding=True
            poll=None
            if allow_stop:
                import msvcrt
                requested=False
                def poll():
                    nonlocal requested
                    while msvcrt.kbhit():
                        ch=msvcrt.getwch()
                        if ch=="0" and not requested:
                            bench.send("0")
                            requested=True
                print("Press 0 for ordinary stop. Independent physical cutoff remains mandatory; use it immediately on fault.")
            bench.send(key)
            end=time.monotonic()+timeout
            reset_announced=reset_seen=False
            while True:
                line=bench.line(end,poll=poll)
                lines.append(line)
                if reset_marker and re.fullmatch(reset_marker,line):
                    if reset_announced:
                        raise RuntimeError("Duplicate intentional reset marker")
                    reset_announced=True
                if reset_announced and not reset_seen and re.match(r"^rst:0xc(?:\s|\(|$)",line):
                    reset_seen=True
                    continue
                if line.startswith(FAULT_PREFIXES):
                    raise RuntimeError("Unexpected controller reset/fault: "+line)
                if line.startswith(terminal):
                    bench.check_terminal(terminal)
                    return lines
        finally:
            bench.close()
