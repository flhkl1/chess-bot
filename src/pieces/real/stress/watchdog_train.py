"""Run a training command; if its log has not grown for --stall seconds (default 360) kill it and restart with --resume (the trainer saves a full checkpoint every ~1000 batches and each
epoch); at most --max_restarts restarts. Every stall / crash / restart is appended with a timestamp to --events, together with any NVRM / suspend / lid lines of `journalctl -k`
since the run started (laptop suspend and NVIDIA ACPI events wedge the CUDA context).
  python watchdog_train.py --log L --events E [--stall 360] [--max_restarts 5] -- cmd args..."""
import argparse
import os
import signal
import subprocess
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("--log", required=True)
ap.add_argument("--events", required=True)
ap.add_argument("--stall", type=int, default=360)
ap.add_argument("--max_restarts", type=int, default=5)
ap.add_argument("cmd", nargs=argparse.REMAINDER)
a = ap.parse_args()
cmd = a.cmd[1:] if a.cmd and a.cmd[0] == "--" else a.cmd


def ev(msg):
    with open(a.events, "a") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {msg}\n")
    print("watchdog:", msg, flush=True)


def journal(since):
    try:
        out = subprocess.run(["journalctl", "-k", "--since", since, "--no-pager"], capture_output=True, text=True, timeout=30).stdout
        hits = [ln for ln in out.splitlines() if any(k in ln for k in ("NVRM", "suspend", "Lid closed", "PM:"))]
        return " | ".join(h[-110:] for h in hits[-6:]) if hits else "none"
    except Exception as e:  # noqa: BLE001
        return f"journalctl unavailable ({e!r})"


restarts = 0
while True:
    start = time.strftime("%Y-%m-%d %H:%M:%S")
    c = list(cmd) + (["--resume"] if restarts else [])
    ev(f"start #{restarts}: {' '.join(c)[:160]}")
    with open(a.log, "a") as lf:
        p = subprocess.Popen(c, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
    last_size, last_t = os.path.getsize(a.log), time.time()
    reason = None
    while p.poll() is None:
        time.sleep(15)
        sz = os.path.getsize(a.log)
        if sz != last_size:
            last_size, last_t = sz, time.time()
        elif time.time() - last_t > a.stall:
            reason = f"log stalled for {int(time.time() - last_t)} s"
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
            break
    if reason is None and p.returncode == 0:
        ev("finished OK")
        sys.exit(0)
    reason = reason or f"exit code {p.returncode}"
    ev(f"{reason}; NVRM/suspend lines since {start}: {journal(start)}")
    restarts += 1
    if restarts > a.max_restarts:
        ev("giving up: too many restarts")
        sys.exit(1)
