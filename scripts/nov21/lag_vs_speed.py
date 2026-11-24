"""Summarise joint_test.py runs: per run, the elbow's (and shoulder's) commanded speed while moving and how far
behind it fell, plus peak load and whether the run aborted. usage: python lag_vs_speed.py runs/test_* [runs/<hover>]"""
import json
import sys
from pathlib import Path

import numpy as np

J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
for d in sys.argv[1:]:
    d = Path(d)
    if (d / "log.jsonl").exists():
        rows = [json.loads(l) for l in open(d / "log.jsonl")]
        t = np.array([r["t"] for r in rows])
        cmd = np.array([r["cmd_deg"][:5] for r in rows])
        err = np.abs(np.array([r["err_deg"][:5] for r in rows]))
        load = np.array([[r["Present_Load"][j] if isinstance(r["Present_Load"], dict) else 0 for j in J] for r in rows])
        aborted = not (d / "summary.json").exists() or len(json.load(open(d / "summary.json"))) < len({r["wp"] for r in rows})
    else:                                    # a runner run (joints.jsonl: cmd / meas in rad)
        rows = [json.loads(l) for l in open(d / "joints.jsonl")]
        t = np.array([r["t"] for r in rows])
        cmd = np.degrees(np.array([r["cmd"][:5] for r in rows]))
        err = np.abs(np.degrees(np.array([r["meas"][:5] for r in rows])) - cmd)
        load = np.zeros_like(cmd)
        aborted = any(json.loads(l).get("event") == "abort" for l in open(d / "events.jsonl"))
    v = np.vstack([np.zeros(5), np.abs(np.diff(cmd, axis=0)) / np.maximum(np.diff(t)[:, None], 1e-3)])
    mv = v[:, 2] > 0.5
    print(f"{d.name:24s} {len(rows) / max(t[-1] - t[0], 1e-3):4.0f} Hz | elbow cmd {np.median(v[mv, 2]) if mv.any() else 0:5.1f} deg/s,"
          f" lag moving median {np.median(err[mv, 2]) if mv.any() else 0:4.1f} max {err[:, 2].max():5.1f} deg, load max {load[:, 2].max():4.0f}"
          f" | lift lag max {err[:, 1].max():4.1f}, load max {load[:, 1].max():4.0f} | {'ABORTED' if aborted else 'ok'}")
