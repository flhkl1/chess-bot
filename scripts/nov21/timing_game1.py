"""#147: the team's game-1 robot moves (runs/20261121_184503: 1.Nf3 g6 2.d4 Bg7 3.c4 Nf6) planned on the twin, timed (a) as the session did, one uniform factor (retime), (b) per segment under the real limits
(real/timing.py), with the servo-model rehearsal of the new timing and the safety layer's validation. Dry run only: nothing opens a port. Writes a JSON report.
python scripts/nov21/timing_game1.py --out report.json [--logged-joints runs/.../joints.jsonl]"""
import argparse, json, os, sys
from argparse import Namespace
from pathlib import Path
import chess
import numpy as np
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
os.environ.setdefault("MUJOCO_GL", "osmesa")
from real import cli as C  # noqa: E402
from real.session import DRY, Session  # noqa: E402
from real.safety import retime, validate_trajectory  # noqa: E402
from real.servo_model import ServoModel  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=None)
ap.add_argument("--config", default=None)
ap.add_argument("--timing", default="topp")
a = ap.parse_args()
ns = Namespace(config=a.config, board_model=None, robot_color="black", slow=False, execute=False, hover=False, port=None, record=None, no_cameras=True, no_recogniser=True, allow_nominal_board=False)
cfg, bm = C.load(ns)
s = Session(cfg, bm, DRY, out=lambda *x: None)
lim = s.base_lim
print("limits: max_speed", lim.max_speed, "joint_speed", lim.joint_speed, "scale", s.scale, flush=True)
moves = ["g1f3", "g7g6", "d2d4", "f8g7", "c2c4", "g8f6"]
board = chess.Board()
rows = []
for k, u in enumerate(moves):
    mv = chess.Move.from_uci(u)
    if k % 2 == 1:                                         # the robot's (black) moves
        plan = s.twin.plan_move(board, mv, s.home.copy())
        if not plan.ok:
            rows.append(dict(move=u, ok=False, why=plan.why)); board.push(mv); continue
        p1, sc = retime(plan, lim, s.scale)                # what the session did: one factor for the whole plan
        T_uniform = plan.duration_s / sc
        plan2, rep = s.timed(plan)
        p2, sc2 = retime(plan2, lim, s.scale)              # the session's own cap check on the new plan (must be 1.0)
        T_new = p2.duration_s / sc2
        bad = validate_trajectory(plan2.traj, plan2.dt, lim, s.twin.tcp_of, 1.0, start_q=s.home)
        # servo-model rehearsal of the NEW stream: lag, stall, overload
        sm = ServoModel()
        sm.reset(plan2.traj[0, :5])
        qs, lagmax, over_t = [], np.zeros(5), 0.0
        gt = s.twin.sag.gravity_torque if hasattr(s.twin, "sag") else None
        stalled_any = False
        for q in plan2.traj:
            load = cfg.load_pct_per_nm * gt(q[:5]) if gt is not None else None
            qm = sm.step(q[:5], plan2.dt, load)
            lagmax = np.maximum(lagmax, np.abs(q[:5] - qm))
            stalled_any |= bool(sm.stalled.any())
        row = dict(move=u, ok=True, ticks=len(plan.traj), planner_s=plan.duration_s, uniform_scale=sc, T_uniform_s=T_uniform, T_topp_s=T_new, scale_after=sc2, validation=bad,
                   peak_joint_dps=np.degrees(np.abs(np.diff(plan2.traj[:, :5], axis=0)).max(0) / plan2.dt).round(1).tolist(), servo_lag_max_deg=np.degrees(lagmax).round(2).tolist(),
                   servo_stall=bool(stalled_any), servo_unloaded=bool(sm.unloaded.any()),
                   segments=[dict(kind=r["kind"], T_old=round(r["T_old"], 2), T_new=round(r["T_new"], 2), binding=r.get("binding")) for r in rep])
        rows.append(row)
        print(f"{u}: planner {plan.duration_s:.1f} s; uniform x{sc:.2f} -> {T_uniform:.1f} s; per-segment topp -> {T_new:.1f} s (x{T_uniform / T_new:.2f}); validation {bad or 'ok'}; servo lag max {np.degrees(lagmax).round(1)} deg stall {stalled_any}", flush=True)
        for r in rep:
            b = r.get("binding") or {}
            print(f"   {r['kind']:5s} rows {r['i0']}-{r['i1']}  {r['T_old']:.2f} -> {r['T_new']:.2f} s  {({k_: round(v_, 2) for k_, v_ in b.items() if k_ != '_peak_util'})}", flush=True)
    board.push(mv)
if a.out:
    json.dump(rows, open(a.out, "w"), indent=1, default=float)
