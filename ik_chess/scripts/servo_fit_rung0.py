"""#189 follow-up: how many of today's rung-0 moves (nov21_validate.RUNG0, clean, current planner) keep clearance >= predicted deviation + 2 mm near pieces (kinds other than move / park)?
A plan that already meets it needs no re-plan; one that does not would have to be re-planned by a planner that takes the margin (not implemented: this is the pass fraction of the EXISTING plans, a lower bound on 'would still plan').
Deviation = |points(q - predicted lag) - points(q)| max over the TCP and distal geoms (absolute, droop included), per tick, from the fitted tracking model on the planned stream.
Cases: no feed-forward; feed-forward gain 1 on a plant equal to the model; feed-forward gain 0.5 on a plant whose stick zone is x0.5 / x1.5 of the model (worst of the three reported as 'ff robust')."""
import json, os, sys
from dataclasses import replace
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import nov21_validate as V
from real.servo_model import tracking_lag_series, reversal_feedforward, FIT189
OUT = sys.argv[1]
cfg, bm, s, rng = V.build("clean", 1, str(V.ROOT / "calib" / "ik_real.json")); tw = s.twin
MARGIN = 2.0
rows = []
for label, fen, uci in V.RUNG0:
    board = chess.Board(fen)
    plan = tw.plan_move(board, chess.Move.from_uci(uci), s._sim_q.copy(), None)
    if not plan.ok:
        rows.append(dict(case=label, ok=False, why=plan.why)); print(rows[-1], flush=True); continue
    q = np.asarray(plan.traj, float)[:, :5]
    n = len(q); t = np.arange(n) * plan.dt
    gt = np.array([tw.sag.gravity_torque(x) for x in q])
    near = np.array([k not in ("move", "park") for k in plan.kinds[:n]])
    clr = 1000.0 * np.asarray(plan.clear_m, float)[:n]
    def margin(c, plant):
        pm = c - tracking_lag_series(t, c, gt, plant)
        dev = np.array([1000 * np.linalg.norm(tw.points_of(pm[i]) - tw.points_of(q[i]), axis=1).max() if (i % 2 == 0 and near[i]) else np.nan for i in range(n)])
        m = np.where(near & np.isfinite(dev), clr - dev - MARGIN, np.nan)
        return float(np.nanmin(m)) if np.isfinite(m).any() else None, float(np.nanmax(dev)) if np.isfinite(dev).any() else None
    sc = lambda f: replace(FIT189, play0_rad=tuple(np.array(FIT189.play0_rad) * f), play_per_nm=tuple(np.array(FIT189.play_per_nm) * f))
    res = dict(case=label, ok=True, near_ticks=int(near.sum()), planned_min_clear_mm=float(np.nanmin(clr[near])) if near.any() else None)
    res["no_ff"] = margin(q, FIT189)
    res["ff_g1_model"] = margin(reversal_feedforward(t, q, gt, FIT189, 1.0), FIT189)
    robust = [margin(reversal_feedforward(t, q, gt, FIT189, 0.5), sc(f)) for f in (0.5, 1.0, 1.5)]
    res["ff_g05_robust"] = (min(m[0] for m in robust if m[0] is not None) if any(m[0] is not None for m in robust) else None, max(m[1] for m in robust if m[1] is not None) if any(m[1] is not None for m in robust) else None)
    rows.append(res); print(json.dumps(res), flush=True)
ok = [r for r in rows if r["ok"] and r["near_ticks"]]
summ = {k: (sum(1 for r in ok if r[k][0] is not None and r[k][0] >= 0), len(ok)) for k in ("no_ff", "ff_g1_model", "ff_g05_robust")}
print("SUMMARY plans (of %d planned, %d with near ticks) with clear >= predicted deviation + %.0f mm everywhere near pieces: %s" % (sum(r["ok"] for r in rows), len(ok), MARGIN, summ))
json.dump(dict(rows=rows, summary=summ, planned=sum(r["ok"] for r in rows), total=len(rows)), open(OUT, "w"), indent=1)
