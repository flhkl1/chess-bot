"""Their logged real runs through OUR pacing / cross-track metric (#147): would our replayer have paced or aborted where the old code moved? For each runs/<dir>/joints.jsonl (cmd, meas): deviation (mm) of the TCP and the distal geoms between
the MEASURED pose and the reference, with the reference = (a) the command minus the standing offset at the start (default), (b) the command minus the servo model's expected lag (expect_servo_lag). usage: nov21_replay_check.py RUN..."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src"))
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.servo_model import LagPredictor  # noqa: E402
from real.session import DRY, Session  # noqa: E402

cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
cfg.setup = dict(cfg.setup); cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
tw = Session(cfg, load_model(str(ROOT / "calib" / "board_model.json")), DRY, out=lambda *a, **k: None).twin
import csv
OUT = {}
try:
    for r in csv.DictReader(open(ROOT / "runs" / "INDEX_20261121.csv")):
        OUT[r["run"]] = (r["outcome"], r["speed"], r["mode"])
except Exception:
    pass
for run in (sys.argv[1:] or sorted(k for k, v in OUT.items() if (ROOT / "runs" / k / "joints.jsonl").exists())):
    p = ROOT / "runs" / run / "joints.jsonl"
    if not p.exists():
        print(run, "no joints.jsonl"); continue
    rows = [json.loads(l) for l in open(p)]
    if len(rows) < 20:
        print(run, "too short"); continue
    t = np.array([r["t"] for r in rows]); c = np.array([r["cmd"][:5] for r in rows]); m = np.array([r["meas"][:5] for r in rows])
    dt = float(np.median(np.diff(t)))
    base = c[0] - m[0]
    lp = LagPredictor(tw.sag.gravity_torque, dt)
    d_a, d_b = [], []
    for i in range(0, len(t), 2):
        pm = tw.points_of(m[i])
        d_a.append(1000 * np.linalg.norm(pm - tw.points_of(c[i] - base), axis=1).max())
        d_b.append(1000 * np.linalg.norm(pm - tw.points_of(c[i] - lp.lag(c[i])), axis=1).max())
    d_a, d_b = np.array(d_a), np.array(d_b)
    # (c) high-pass: the joint-space error (measured - reference) minus its exponential moving average (time constant T): the slowly varying droop is not a deviation, a stall (fast growth) is
    hp = {}
    e = m - (c - base)
    for T in (1.0, 2.0, 4.0):
        a = dt / (T + dt)
        b_ = e[0].copy()
        dd = []
        for i in range(len(t)):
            b_ = b_ + a * (e[i] - b_)
            if i % 2 == 0:
                eh = e[i] - b_
                dd.append(1000 * np.linalg.norm(tw.points_of(c[i] - base + eh) - tw.points_of(c[i] - base), axis=1).max())
        hp[T] = np.array(dd)
    verdict = "stall guard 40 mm: " + ("ABORT" if hp[1.0].max() > 40 else "ok") + f" (max hp {hp[1.0].max():.0f} mm)"
    # near-piece phases (no planned clearance in the old logs: the floor of the rule, 5 mm, is the tightest case): jaw closing / opening (+-1.5 s) or the TCP within 55 mm of the table
    jaw = np.array([r["cmd"][5] for r in rows])
    act = np.zeros(len(t), bool)
    k5 = max(1, int(0.5 / dt))
    act[k5:] = np.abs(jaw[k5:] - jaw[:-k5]) > 0.02
    kk = int(1.5 / dt)
    near = np.zeros(len(t), bool)
    for i0 in np.flatnonzero(act):
        near[max(0, i0 - kk):i0 + kk + 1] = True
    zlow = np.array([tw.tcp_of(m[i])[2] < 0.055 for i in range(len(t))])
    near = (near | zlow)[::2][:len(hp[1.0])]
    hp1 = hp[1.0][:len(near)]
    nh = hp1[near] if near.any() else np.array([0.0])
    nv = f"near-piece max hp {nh.max():4.1f} mm ({near.sum()} ticks; margin to 5 mm: {5.0 - nh.max():+.1f})"
    hps = verdict + " | " + nv + " | " + " | ".join(f"hp T={T:g}s max {v.max():4.1f} >3mm {100 * (v > 3).mean():3.0f}%" for T, v in hp.items())
    oc = OUT.get(run, ("?", "?", "?"))
    print(f"{run} [{oc[0][:28]} | {oc[2]} x{oc[1]}]: {len(t)} rows, dt {dt:.3f}s | ref=start offset: max {d_a.max():5.1f} mm, >3 mm {100 * (d_a > 3).mean():4.0f}% of ticks, >10 mm {100 * (d_a > 10).mean():4.0f}% | ref=servo model: max {d_b.max():5.1f}, >3 {100 * (d_b > 3).mean():4.0f}%, >10 {100 * (d_b > 10).mean():4.0f}% | {hps}", flush=True)
