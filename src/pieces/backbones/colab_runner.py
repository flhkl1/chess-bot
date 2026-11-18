"""Colab job-queue runner (issue #58). Reads Drive/chess_data/backbones/queue.json = [{"name": ..., "cmd": "shell command run from /content/repo"}], runs every job
without a Drive/.../out/<name>/DONE marker (outputs under /content/out/<name> are copied to Drive when the job ends; log to Drive), polls for new jobs for
IDLE_MIN minutes after the queue is empty, then exits; the notebook's third cell calls google.colab.runtime.unassign() (it needs the kernel, so it cannot run inside this subprocess). GPU name, wall time and a unit estimate go into each DONE file."""
import json
import os
import shutil
import subprocess
import sys
import time

D = "/content/drive/MyDrive/chess_data/backbones"
UNITS_H = {"A100": 11.77, "L4": 4.82, "T4": 1.84}
PAR = int(os.environ.get("PAR", 3))
IDLE_MIN = float(os.environ.get("IDLE_MIN", 0))  # 0: exit as soon as no job is left (Drive FUSE caches queue.json, so polling for NEW jobs does not work: start a new runtime instead)


def gpu():
    try:
        n = subprocess.run(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"], capture_output=True, text=True).stdout.strip()
    except Exception:  # noqa: BLE001
        n = "none"
    return n


def run_job(job, g):
    name = job["name"]
    out, log = f"/content/out/{name}", f"{D}/logs/{name}.log"
    os.makedirs(out, exist_ok=True)
    os.makedirs(f"{D}/logs", exist_ok=True)
    t0 = time.time()
    env = dict(os.environ, OUT=out)
    with open(log, "w") as f:
        f.write(f"GPU {g}\n$ {job['cmd']}\n")
        f.flush()
        pr = subprocess.Popen(job["cmd"], shell=True, cwd="/content/repo", stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env, text=True, bufsize=1)
        for line in pr.stdout:  # tee: Drive log AND this process's stdout (the notebook cell shows it)
            f.write(line)
            f.flush()
            print(f"[{name}] {line}", end="", flush=True)
        rc = pr.wait()
    h = (time.time() - t0) / 3600
    key = next((k for k in UNITS_H if k in g), None)
    info = {"name": name, "rc": rc, "gpu": g, "hours": h, "units_est": h * UNITS_H.get(key, 0)}
    dst = f"{D}/out/{name}"
    os.makedirs(dst, exist_ok=True)
    for fn in os.listdir(out):
        p = os.path.join(out, fn)
        shutil.copy(p, dst) if os.path.isfile(p) else shutil.copytree(p, os.path.join(dst, fn), dirs_exist_ok=True)
    json.dump(info, open(f"{dst}/DONE" if rc == 0 else f"{dst}/FAILED", "w"))
    shutil.rmtree(out, ignore_errors=True)
    print(info, flush=True)


def heartbeat(state):
    while True:
        time.sleep(120)
        try:
            g = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total", "--format=csv,noheader"], capture_output=True, text=True).stdout.strip()
        except Exception:  # noqa: BLE001
            g = "nvidia-smi n/a"
        print(f"[heartbeat {time.strftime('%H:%M:%S')}] running {state['job']} for {(time.time() - state['t0']) / 60:.0f} min | GPU util, mem: {g}", flush=True)


def main():
    import threading

    state = {"job": None, "t0": time.time()}
    threading.Thread(target=heartbeat, args=(state,), daemon=True).start()
    g = gpu()
    print("GPU:", g, flush=True)
    print("[phase] loading queue", flush=True)
    idle = time.time()
    t_start = time.time()
    while True:
        if time.time() - t_start > float(os.environ.get('MAX_HOURS', 3.5)) * 3600:
            print('[deadline] MAX_HOURS reached: not starting new jobs', flush=True)
            break
        q = json.load(open(f"{D}/queue.json")) if os.path.exists(f"{D}/queue.json") else []
        todo = [j for j in q if not (os.path.exists(f"{D}/out/{j['name']}/DONE") or os.path.exists(f"{D}/out/{j['name']}/FAILED"))]
        if todo:
            if todo[0]["name"].startswith("eval_"):  # inference-only jobs: run up to PAR at once so the GPU stays busy
                from concurrent.futures import ThreadPoolExecutor

                evs = [j for j in todo if j["name"].startswith("eval_")]
                state.update(job="evals " + ",".join(j["name"] for j in evs), t0=time.time())
                with ThreadPoolExecutor(PAR) as ex:
                    list(ex.map(lambda j: run_job(j, g), evs))
            else:
                state.update(job=todo[0]["name"], t0=time.time())
                run_job(todo[0], g)
            state["job"] = "(next job or exit)"
            idle = time.time()
            continue
        if time.time() - idle > IDLE_MIN * 60:
            break
        time.sleep(20)
    print("queue empty: the notebook's last cell releases the runtime", flush=True)


if __name__ == "__main__":
    main()
