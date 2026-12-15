"""Recording hook for the demo video: per-camera mp4 (raw, undistorted-free, what the camera saw), a joint log
(jsonl: commanded vs measured per tick), and an event log (jsonl). Stops itself when the disk is nearly full."""
from __future__ import annotations

import json
import shutil
import threading
import time
from pathlib import Path

import numpy as np


class Recorder:
    def __init__(self, out_dir, cameras: dict | None = None, fps=15.0, min_free_gb=2.0, session=None, driver=None, telemetry_every=5):
        self.dir = Path(out_dir) / (session or time.strftime("%Y%m%d_%H%M%S"))
        self.dir.mkdir(parents=True, exist_ok=True)
        self.cams, self.fps, self.min_free = cameras or {}, fps, min_free_gb * 1e9
        self._joint = open(self.dir / "joints.jsonl", "w")
        self._events = open(self.dir / "events.jsonl", "w")
        self._stop = threading.Event()
        self._threads = []
        self.stopped_for_disk = False
        self.t0 = time.time()
        self.driver, self.telemetry_every = driver, max(1, int(telemetry_every))      # Present_Load / Torque_Enable / Status per joint every `telemetry_every` ticks (read-only bus reads; 3 packets, so not every 20 ms tick)
        for name, cam in self.cams.items():
            th = threading.Thread(target=self._video, args=(name, cam), daemon=True)
            th.start()
            self._threads.append(th)

    def disk_ok(self) -> bool:
        return shutil.disk_usage(self.dir).free > self.min_free

    def _video(self, name, cam):
        import cv2
        w = None
        last_prev = 0.0
        period = 1.0 / self.fps
        nxt = time.time()
        while not self._stop.is_set():
            if not self.disk_ok():
                self.stopped_for_disk = True
                self.event("disk_low", camera=name)
                break
            try:
                rgb = cam.latest(raw=True)
            except Exception:
                time.sleep(0.05)
                continue
            if w is None:
                h, wd = rgb.shape[:2]
                w = cv2.VideoWriter(str(self.dir / f"{name}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (wd, h))
            bgr = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2BGR)
            w.write(bgr)
            if time.time() - last_prev > 0.3:              # the live view page (camlock.py) keeps updating during a run
                last_prev = time.time()
                try:
                    from .camlock import PREVIEW_DIR
                    vis = cv2.resize(bgr, (960, 540))
                    cv2.putText(vis, f"{name} (run in progress)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
                    view = {"diagonal": "side"}.get(name, name)
                    tmp = PREVIEW_DIR / f"preview_{view}.run.tmp.jpg"
                    cv2.imwrite(str(tmp), vis)
                    tmp.replace(PREVIEW_DIR / f"preview_{view}.jpg")
                except Exception:      # noqa: BLE001  (a preview must never disturb the recording)
                    pass
            nxt += period
            time.sleep(max(0.0, nxt - time.time()))
        if w is not None:
            w.release()

    def event(self, kind, **kw):
        self._events.write(json.dumps({"t": round(time.time() - self.t0, 3), "event": kind, **kw}, default=_j) + "\n")
        self._events.flush()

    def _grip_check(self, rec, q, qm):
        """LOG-ONLY grip check (ik_chess.grip_check, user 2026-11-24): feeds the gripper command, measurement and (when this tick read it) Present_Load % to the state machine; its verdicts become event lines
        (grip_close / grip_lost / grip_hold_end). It never stops, slows or alters anything and never raises."""
        try:
            if getattr(self, "_grip_watch", None) is None:
                from ik_chess.grip_check import REAL_PARAMS, GripWatch
                self._grip_watch = GripWatch(REAL_PARAMS)
            load = rec.get("load")
            for ev in self._grip_watch.update(rec["t"], float(q[5]), float(qm[5]), None if not load else float(load[5])):
                self.event(ev.pop("event"), **ev)
        except Exception:          # noqa: BLE001
            pass

    def on_replay(self, kind, x):
        """Replayer hook: ('tick', (i, q_cmd, q_meas[, phase])) or ('abort', why)."""
        if kind == "tick":
            i, q, qm = x[:3]
            rec = {"t": round(time.time() - self.t0, 3), "i": i, "cmd": np.round(q, 4).tolist(), "meas": np.round(qm, 4).tolist()}
            if len(x) > 3:
                rec["phase"] = x[3]
            if len(x) > 4 and x[4] is not None and np.abs(np.asarray(x[4], float) - np.asarray(q, float)).max() > 1e-4:
                rec["sent"] = np.round(x[4], 4).tolist()               # what went to the servos when it differs from the plan (sag feed-forward, droop trim, jaw cap)
            if self.driver is not None and hasattr(self.driver, "read_telemetry") and i % self.telemetry_every == 0:
                try:
                    rec.update(self.driver.read_telemetry())          # {"load": [%], "torque": [0/1], "status": [flags]} per joint (JOINT_NAMES order)
                except Exception as e:                                # a glitching read must never stop the run or the log
                    rec["telemetry_error"] = str(e)[:80]
            self._joint.write(json.dumps(rec) + "\n")
            if i % 10 == 0:
                self._joint.flush()
            self._grip_check(rec, q, qm)
        elif kind == "drift_warn":                   # log-only warning of the replayer's drift check (#189): an event line, nothing else
            self.event("drift_warn", **x)
        else:
            self._joint.flush()       # an abort can end in a hard crash (2026-11-21: core dump): keep the log up to it
            self.event(kind, why=x)

    def close(self):
        self._stop.set()
        for th in self._threads:
            th.join(timeout=2)
        self._joint.close()
        self._events.close()


def _j(o):
    return o.tolist() if hasattr(o, "tolist") else str(o)
