"""Shared firmware campaign transport. No implicit resets, retries or arming."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

FAULT_PREFIXES=("rst:","Guru Meditation","assert failed:","abort()")

def build_and_capture(args, root, folder, image, ready, key, terminal, *, fence=False, timeout=180, allow_stop=False):
    """One image, exact identity handshake, one authorized selector, raw evidence."""
    idf=os.environ.get("IDF_PATH")
    if not idf:
        raise RuntimeError("Run inside the ESP-IDF environment (IDF_PATH missing)")
    build=(args.build_dir or Path(tempfile.gettempdir())/"gp-dreg-campaign").resolve()
    if build==root or build in root.parents or (os.name=="nt" and len(str(build))>90):
        raise RuntimeError("Use a short external build directory")
    from run_regression import Bench
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("PySerial unavailable") from exc
    cmd=[sys.executable,str(Path(idf)/"tools"/"idf.py"),"-B",str(build),
         f"-DTEST={image}",f"-DTEST_JOINT={args.joint}",f"-DTEST_NODE={args.node}",
         "-DTWAI_DIAG_SAMPLE_PERMILL=0","-DTWAI_DIAG_TX_FENCE=OFF",
         "-DD2D_TX_IDLE_FENCE="+("ON" if fence else "OFF"),"-p",args.port,"build","flash"]
    subprocess.run(cmd,cwd=root,check=True)
    lines=[]
    with (folder/(image+".log")).open("w",encoding="utf-8",buffering=1) as log:
        bench=Bench(args.port,log,args.joint,args.node)
        try:
            end=time.monotonic()+30
            while True:
                line=bench.line(end)
                if line==ready:
                    break
                if line.startswith(("Guru Meditation","assert failed:","abort()")):
                    raise RuntimeError("Controller fault before dispatch")
                if "_READY," in line and line.startswith(("REG3O_","REG3R_","REG4P_","REG4K_","REG4W_","REG_READY,")):
                    raise RuntimeError("Unexpected image or identity: "+line)
            poll=None
            if allow_stop:
                if os.name!="nt":
                    raise RuntimeError("Motion console stop bridge currently reviewed for Windows only; no arming")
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
            while True:
                line=bench.line(end,poll=poll)
                lines.append(line)
                if line.startswith(FAULT_PREFIXES):
                    raise RuntimeError("Unexpected controller reset/fault: "+line)
                if line.startswith(terminal):
                    return lines
        finally:
            bench.close()
