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
for run in sys.argv[1:]:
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
    print(f"{run}: {len(t)} rows, dt {dt:.3f}s | ref=start offset: max {d_a.max():5.1f} mm, >3 mm {100 * (d_a > 3).mean():4.0f}% of ticks, >10 mm {100 * (d_a > 10).mean():4.0f}% | ref=servo model: max {d_b.max():5.1f}, >3 {100 * (d_b > 3).mean():4.0f}%, >10 {100 * (d_b > 10).mean():4.0f}%", flush=True)
