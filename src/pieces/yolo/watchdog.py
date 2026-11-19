"""Run train_yolo.py under a liveness watchdog (put this inside the dibs job):  python watchdog.py [--stale 360 --max_restarts 5] -- <train_yolo.py args>
The trainer runs in its own session; if its heartbeat file has not been touched for --stale seconds (a CUDA job frozen after the laptop slept, GPU 0%) or it exits non-zero,
the whole process group is SIGKILLed and the trainer restarts (it resumes from last.pt if one exists). Every restart is logged with a timestamp. Exit 0 when the trainer finishes."""
import argparse
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ycommon as Y

ap = argparse.ArgumentParser()
ap.add_argument("--stale", type=float, default=360)
ap.add_argument("--max_restarts", type=int, default=5)
ap.add_argument("--poll", type=float, default=15)
ap.add_argument("rest", nargs=argparse.REMAINDER)
a = ap.parse_args()
args = [x for x in a.rest if x != "--"]
name = args[args.index("--name") + 1]
hb = f"{Y.WORK}/runs/{name}.heartbeat"
os.makedirs(f"{Y.WORK}/runs", exist_ok=True)
env = dict(os.environ, PYTHONPATH="/home/andrew/berkeley/cs180/final_project/yolo_pkgs", YOLO_AUTOINSTALL="false", YOLO_CONFIG_DIR=f"{Y.WORK}/ultralytics_cfg", PYTHONUNBUFFERED="1")
restarts = 0
while True:
    with open(hb, "w") as f:
        f.write(str(time.time()))
    p = subprocess.Popen([sys.executable, f"{HERE}/train_yolo.py", *args], env=env, cwd=Y.WEIGHTS, start_new_session=True)
    print(f"[watchdog] {time.strftime('%F %T')} started pid {p.pid} (restart {restarts})", flush=True)
    reason = None
    while reason is None:
        time.sleep(a.poll)
        rc = p.poll()
        if rc is not None:
            if rc == 0:
                print(f"[watchdog] {time.strftime('%F %T')} trainer finished OK", flush=True)
                sys.exit(0)
            reason = f"trainer exited with code {rc}"
        elif time.time() - os.path.getmtime(hb) > a.stale:
            reason = f"heartbeat stale > {a.stale:.0f}s"
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
    restarts += 1
    print(f"[watchdog] {time.strftime('%F %T')} RESTART {restarts}/{a.max_restarts}: {reason}", flush=True)
    if restarts > a.max_restarts:
        print("[watchdog] giving up", flush=True)
        sys.exit(1)
