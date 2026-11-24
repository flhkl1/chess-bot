"""Colab cost guard for the notebooks: a heartbeat line at least every `heartbeat_s` seconds (so no cell is ever silent), an idle watchdog that
releases the runtime when no job process has run for `idle_minutes`, and `finish()` which reports the compute used and releases the runtime.

  import colab_guard as G; G.start(jobs=("finetune_real", "eval_e2e", "collect_mac"), idle_minutes=8, heartbeat_s=120, units_per_hour=11.77)
  ... cells ...
  G.finish()        # last cell: prints elapsed hours and units, then google.colab.runtime.unassign()

A job is any process whose command line contains one of `jobs`. The idle clock only starts after the first job has been seen or after `grace_minutes`
(setup takes a while) and resets whenever a job is running. `now`/`running` are injectable for tests.
"""
from __future__ import annotations

import os
import threading
import time

_state = {}


def _running(jobs) -> bool:
    """True if some other process's command line contains one of `jobs` (scans /proc; excludes this process)."""
    me = os.getpid()
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            cmd = open(f"/proc/{d}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="ignore")
        except OSError:
            continue
        if any(j in cmd for j in jobs):
            return True
    return False


def gpu_stats() -> tuple[float, float, float]:
    """(utilisation %, memory used GiB, memory total GiB) of GPU 0 from nvidia-smi; (-1, -1, -1) without one."""
    import subprocess
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=20).stdout.strip().splitlines()[0]
        u, mu, mt = [float(x) for x in out.split(",")]
        return u, mu / 1024.0, mt / 1024.0
    except Exception:
        return -1.0, -1.0, -1.0


def check_idle(state: dict, now: float, running: bool, idle_minutes: float, grace_minutes: float) -> bool:
    """True when the runtime should be released: no job for `idle_minutes` (the first job gets `grace_minutes` to appear)."""
    if running:
        state["seen"], state["last_busy"] = True, now
        return False
    limit = idle_minutes if state.get("seen") else grace_minutes
    return now - state.get("last_busy", state["t0"]) > limit * 60


def start(jobs=("finetune_real", "eval_e2e", "collect_mac"), idle_minutes=8.0, heartbeat_s=120.0, units_per_hour=0.0, grace_minutes=25.0, release=None, out_dir=None):
    release = release or _release
    st = _state
    st.update(t0=time.time(), units_per_hour=units_per_hour, stop=False, seen=False, out_dir=out_dir)

    def loop():
        n = 0
        while not st["stop"]:
            time.sleep(heartbeat_s)
            n += 1
            busy = _running(jobs)
            h = (time.time() - st["t0"]) / 3600
            u, mu, mt = gpu_stats()
            print(f"{time.strftime('%H:%M:%S')} heartbeat {n}: {h:.2f} h, ~{h * units_per_hour:.1f} units, job running: {busy}, "
                  f"GPU util {u:.0f}%, mem {mu:.1f}/{mt:.1f} GiB", flush=True)
            if check_idle(st, time.time(), busy, idle_minutes, grace_minutes):
                print(f"{time.strftime('%H:%M:%S')} no job for {idle_minutes:g} min: releasing the runtime", flush=True)
                release()
                return

    threading.Thread(target=loop, daemon=True).start()


def _release():
    from google.colab import runtime
    runtime.unassign()


def finalize(status: str, release=None, flush=None):
    """Write the DONE / FAILED / INTERRUPTED marker next to the run's outputs on Drive, flush Drive, and ALWAYS release the runtime (nested finally:
    nobody may be watching, and an attached runtime bills even when idle). `status` may carry detail after the first word."""
    _state["stop"] = True
    try:
        d = _state.get("out_dir")
        if d:
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, status.split()[0]), "w") as f:
                f.write(status + "\n")
        print(f"[final] {status}", flush=True)
        if flush is not None:
            flush()
        else:
            try:
                from google.colab import drive
                drive.flush_and_unmount()
            except Exception as e:                      # not on Colab / nothing mounted
                print("[final] drive flush skipped:", repr(e), flush=True)
    finally:
        (release or _release)()


class guarded:
    """`with guarded("eval A"):` prints a phase line; on KeyboardInterrupt / any exception it writes INTERRUPTED / FAILED, flushes Drive and releases the runtime."""

    def __init__(self, phase: str, release=None, flush=None):
        self.phase, self.release, self.flush = phase, release, flush

    def __enter__(self):
        h = (time.time() - _state.get("t0", time.time())) / 3600
        print(f"{time.strftime('%H:%M:%S')} [phase] {self.phase} ({h:.2f} h so far)", flush=True)
        return self

    def __exit__(self, et, ev, tb):
        if et is None:
            return False
        import traceback
        tb_lines = "".join(traceback.format_exception(et, ev, tb)).splitlines()[-30:]     # the raw exception, visible in the cell at once
        print(f"{time.strftime('%H:%M:%S')} [error in {self.phase}] last {len(tb_lines)} lines of the traceback:\n" + "\n".join(tb_lines), flush=True)
        status = "INTERRUPTED" if issubclass(et, KeyboardInterrupt) else f"FAILED {et.__name__}: {str(ev)[:120]}"
        finalize(f"{status} in {self.phase}", release=self.release, flush=self.flush)
        return False


def finish(release=None, flush=None):
    h = (time.time() - _state["t0"]) / 3600
    print(f"FINISHED: {h:.2f} h on this runtime, ~{h * _state['units_per_hour']:.1f} compute units (estimate from the Colab rate); releasing the runtime", flush=True)
    finalize("DONE", release=release, flush=flush)


import math
import re

_STEP = re.compile(r"^step\s+(\d+)\s*/\s*\d+\b.*?\bloss\s+(\S+)\s+gnorm\s+(\S+)")
_VAL = re.compile(r"\[val\]\s+step\s+(\d+)\b.*?:\s+loss\s+(\S+)")


def parse_train_line(line: str) -> dict:
    """Numbers from one finetune_real log line: {'step', 'loss', 'gnorm'} for a step line, {'val_step', 'val_loss'} for a [val] line, {} otherwise.
    Only these fields are ever judged; a metric that prints nan for another reason (e.g. '<=5cm nan, n=0') is NOT a divergence."""
    m = _STEP.match(line.strip())
    if m:
        return dict(step=int(m.group(1)), loss=_f(m.group(2)), gnorm=_f(m.group(3)))
    m = _VAL.search(line)
    if m:
        return dict(val_step=int(m.group(1)), val_loss=_f(m.group(2)))
    return {}


def _f(x: str) -> float:
    try:
        return float(x)
    except ValueError:
        return float("nan")


class TrainWatch:
    """Aborts a run only on evidence: a non-finite training loss / grad norm / val loss (parsed numbers, math.isnan / isinf, never a substring match),
    or, at `abort_step`, a training loss that has not fallen below `ratio` x its early mean while the val loss has not improved."""

    def __init__(self, abort_step: int = 300, ratio: float = 0.9):
        self.abort_step, self.ratio = abort_step, ratio
        self.losses, self.vals = {}, []

    def feed(self, line: str):
        d = parse_train_line(line)
        for k in ("loss", "gnorm", "val_loss"):
            if k in d and (math.isnan(d[k]) or math.isinf(d[k])):
                return f"non-finite {k} ({d[k]}) in: {line.strip()[:160]}"
        if "step" in d:
            self.losses[d["step"]] = d["loss"]
        if "val_loss" in d:
            self.vals.append(d["val_loss"])
        if self.losses and max(self.losses) >= self.abort_step:
            early = [v for s, v in self.losses.items() if s <= 50]
            late = [v for s, v in self.losses.items() if self.abort_step - 50 <= s <= self.abort_step + 30]
            if early and late and len(self.vals) >= 3 and sum(late) / len(late) > self.ratio * sum(early) / len(early) and self.vals[-1] >= self.vals[0]:
                return (f"loss not falling by step {self.abort_step} (train {sum(early) / len(early):.3f} -> {sum(late) / len(late):.3f}, "
                        f"val {self.vals[0]:.3f} -> {self.vals[-1]:.3f})")
        return None
