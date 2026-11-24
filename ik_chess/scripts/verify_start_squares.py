"""Start-position grasp planning check for the final long arm: every square of ranks 1, 2 (white arm) and 7, 8 (black arm) on a
57 mm board, borders given on the command line. Planning only (collision-checked grasp, oracle piece pose), then real
pick-and-place of the pawns c7-f7 (c5/d5/e5/f5) with the black arm.
python verify_start_squares.py ARM BORDER [--exec]"""
import json, sys
from pathlib import Path
import chess, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld

arm, bd = sys.argv[1], float(sys.argv[2])
do_exec = "--exec" in sys.argv
import os
L = layout_for(default_square(arm), arm, border=bd, two_robots=True, piece_set=os.environ.get("IK_SET", "kripner"), **({'near_gap': float(os.environ['IK_GAP'])} if os.environ.get('IK_GAP') else {}))
w = SimWorld(L, seed=int(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3].isdigit() else 5, arm=arm, offset_frac=0.10)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "oracle")
b = chess.Board()
pl.reset(b)
rows = []
for sq, nm in sorted(pl.sq2name.items()):
    rank = int(sq[1])
    if rank not in (1, 2, 7, 8):
        continue
    k = 1 if rank in (1, 2) else 0
    mo = mos[k]
    mo.gh_bump = 0.0
    keep = None
    for bump in (0.0, 0.003 * L.piece_scale, 0.006 * L.piece_scale):
        mo.gh_bump = bump
        plan = mo.plan_descent(nm, w.pos(nm)[:2], np.array([0.0, 0.2, 0.6, 1.0, 0.0]), mo.z_top)
        if plan is not None and not plan.get("blocked"):
            break
    ok = plan is not None and not plan.get("blocked")
    rows.append(dict(sq=sq, piece=nm, arm=k, ok=ok, clear_mm=None if plan is None else round(plan["clear"] * 1000, 1),
                     tilt=None if plan is None else plan["tilt"], yaw_deg=None if plan is None else int(np.degrees(plan["yaw"]) % 360),
                     bump_mm=round(mo.gh_bump * 1000, 1)))
    print(rows[-1], flush=True)
res = dict(arm=arm, border=bd, square=L.square, planning=rows)
if do_exec:
    ex = []
    for mv in ("c7c5", "d7d5", "e7e5", "f7f5"):
        w2 = SimWorld(L, seed=7, arm=arm, offset_frac=0.10)
        w2.reset_arms()
        m2 = [Skills(w2, k) for k in range(2)]
        p2 = Player(w2, m2, "oracle")
        bb = chess.Board()
        bb.push_san("e4")
        p2.reset(bb)
        r = p2.play(bb, chess.Move.from_uci(mv))
        ex.append(dict(move=mv, ok=r.ok, phase=r.phase, why=r.why, err_mm=r.err_mm, tilt=r.max_tilt, knocked=r.knocked, sim_s=r.sim_s))
        print(ex[-1], flush=True)
    res["exec"] = ex
out = Path(__file__).resolve().parents[2] / "results" / "ik_chess" / f"verify_start_{arm.replace(':', '_').replace(',', '_')}_b{int(bd * 1000)}_gap{os.environ.get('IK_GAP', 'default')}.json"
json.dump(res, open(out, "w"), indent=1, default=float)
print("planning ok", sum(r["ok"] for r in rows), "of", len(rows))
