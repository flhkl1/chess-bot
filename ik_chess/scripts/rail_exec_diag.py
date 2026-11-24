"""Diagnosis of an executed-move tracking failure (docs/SIMUL_RAIL.md 3d): run one move at a base height, record every servo tick (joint lag, joint speed, actuator torque against the 2.94 N.m limit, TCP, time),
print the ticks around the failure and the per-joint maxima.   python rail_exec_diag.py OUT.json --raise-mm 103.3 --move e2e4"""
import argparse
import json
import sys
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "src" / "robot")); sys.path.insert(0, str(Path(__file__).resolve().parent))
import matrix_check as MC  # noqa: E402
from rail_exec import CASES  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--raise-mm", type=float, default=103.3); ap.add_argument("--move", default="e2e4"); ap.add_argument("--speed", type=float, default=1.0)
a = ap.parse_args()
ps = MC.resolve_set("fide_c02")
fen, uci = CASES[a.move]
L = layout_for(0.057, "ext:140,150", near_gap=0.100, border=0.025, piece_set=ps, robot_white=True).with_(hinge_gap=0.0, board_thick=0.020, arm_raise=a.raise_mm * 1e-3)
w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
b = chess.Board(fen); w.setup(b); w.reset_arms()
mo = Skills(w, 0, log=None); pl = Player(w, mo, "oracle"); pl.reset(b)
srv = w.srv; m, d = w.m, w.d
rows = []
orig_tick = srv.tick
rb = srv.rb
def tick(q_cmd, *aa, **kk):
    r = orig_tick(q_cmd, *aa, **kk)
    q = np.array([d.qpos[x] for x in rb["qadr"]]); qd = np.array([d.qvel[x] for x in rb["vadr"]])
    f = np.array([d.actuator_force[i] for i in range(min(m.nu, 6))]) if m.nu else np.zeros(6)
    rows.append((float(d.time), (np.asarray(q_cmd, float)[:5] - q[:5]).tolist(), qd[:5].tolist(), f[:5].tolist(), q[:5].tolist()))
    return r
srv.tick = tick
r = pl.play(b, chess.Move.from_uci(uci))
print("ok", r.ok, r.phase, r.why)
arr = rows
lag = np.array([x[1] for x in arr]); vel = np.array([x[2] for x in arr]); frc = np.array([x[3] for x in arr]); qq = np.array([x[4] for x in arr]); t = np.array([x[0] for x in arr])
jn = ["pan", "lift", "elbow", "wrist", "roll"]
print("ticks", len(t), "t_end", t[-1])
print("per joint at the last tick: lag(rad)", np.round(lag[-1], 3), "speed(rad/s)", np.round(vel[-1], 2), "actuator force(N.m)", np.round(frc[-1], 2), "q(deg)", np.round(np.rad2deg(qq[-1]), 1))
print("per joint max |lag|", np.round(np.abs(lag).max(0), 3), "max |speed|", np.round(np.abs(vel).max(0), 2), "max |force|", np.round(np.abs(frc).max(0), 2))
Path(a.out).write_text(json.dumps(dict(ok=bool(r.ok), phase=r.phase, why=str(r.why), t_end=float(t[-1]), last_lag=lag[-1].tolist(), last_speed=vel[-1].tolist(), last_force=frc[-1].tolist(), last_q_deg=np.rad2deg(qq[-1]).tolist(),
                                       max_lag=np.abs(lag).max(0).tolist(), max_speed=np.abs(vel).max(0).tolist(), max_force=np.abs(frc).max(0).tolist(), tail=[dict(t=x[0], lag=x[1], speed=x[2], force=x[3], q_deg=np.rad2deg(x[4]).tolist()) for x in arr[-12:]])))
