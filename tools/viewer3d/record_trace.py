"""[viewer3d copy for the LONG arm, 57 mm squares] Demo videos (#237 clock press): record the black e7e5 move (after e2e4, not recorded) of the determinism game (extended arm, 40 mm squares, seed 5) as a replayable trace
against the worktree --root, at IK_NOSLIP=--noslip. Also measures, per control tick during the clock press, the arm's contact force on the clock BODY and the button depth, and
writes the peaks next to the trace (<out>.json) so the video states what really happened.
    python record_press_trace.py --root WORKTREE --noslip 5 --out OUT.trace.npz [--moves e2e4,e7e5 --record-from 1]"""
import argparse, json, os, sys, time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--root", required=True); ap.add_argument("--noslip", type=int, default=0); ap.add_argument("--out", required=True)
ap.add_argument("--moves", default="e2e4,e7e5"); ap.add_argument("--record-from", type=int, default=1, help="index of the first recorded move")
ap.add_argument("--every", type=int, default=4); ap.add_argument("--no-monitor", action="store_true")
a = ap.parse_args()
ROOT = Path(a.root).resolve()
os.environ["IK_NOSLIP"] = str(a.noslip)
os.environ.setdefault("MUJOCO_GL", "osmesa")      # no rendering here: state recording only
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "src")]
import chess
import mujoco
import numpy as np

from ik_chess.record import Trace
from simtest.cases import Case
from simtest.runner import build

w, mo, pl, b = build(Case(seed=5, arm="ext:140,150", square=0.057, border=0.025))
arm_g = set(int(g) for g in mo.cl.arm_g)
worst = dict(body_n=0.0, depth_m=0.0, press_ticks=0)
f6 = np.zeros(6)


def hook(srv):
    if getattr(mo, "_kind", None) != "press":
        return
    worst["press_ticks"] += 1
    for who in "wb":
        worst["depth_m"] = max(worst["depth_m"], w.button_depth(who))
    for i in range(w.d.ncon):
        c = w.d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in arm_g) != (g2 in arm_g) and w.m.geom(g2 if g1 in arm_g else g1).name == "clock_body":
            mujoco.mj_contactForce(w.m, w.d, i, f6)
            worst["body_n"] = max(worst["body_n"], abs(float(f6[0])))


moves = a.moves.split(",")
tr = None
nm = {}
res = {}
t0 = time.time()
for k, uci in enumerate(moves):
    mv = chess.Move.from_uci(uci)
    if k == a.record_from:
        tr = Trace(w, every=a.every)
        tr.attach_skills([mo])
        tr.caption = f"Move {b.san(mv)}"
        w.clock.hooks.append(hook)
        if a.no_monitor:
            sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
            import nomonitor
            nm = nomonitor.install(mo.srv, tr)
        worst.update(body_n=0.0, depth_m=0.0, press_ticks=0)
    try:
        r = pl.play(b, mv)
        res = dict(ok=bool(r.ok), phase=r.phase, why=str(r.why)[:300])
    except Exception as e:      # noqa: BLE001
        res = dict(ok=False, phase="exception", why=repr(e)[:300])
    if not res["ok"]:
        break
    b.push(mv)
res.update(**nm, no_monitor=bool(a.no_monitor), san=chess.Board().san(chess.Move.from_uci(moves[-1])) if len(moves) == 1 else {"e7e5": "e5"}.get(moves[-1], moves[-1]), uci=moves[-1], noslip=a.noslip, arm="ext:140,150", square_mm=57, seed=5,
           clock_body_peak_N=round(worst["body_n"], 2), button_depth_peak_mm=round(1000 * worst["depth_m"], 1), button_travel_mm=round(1000 * w.L.button_travel, 1),
           press_ticks=worst["press_ticks"], frames=tr.frames(), wall_s=round(time.time() - t0), root=str(ROOT))
tr.hold(40)
tr.save(a.out)
Path(a.out + ".json").write_text(json.dumps(res, indent=1))
print(json.dumps(res))
