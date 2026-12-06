"""#345 slides: kinematic reach (NOT a claim; executed hops decide) of ONE board for a carriage that may stand anywhere along the rail. For each square and each carriage position dx (mm from the board centre, step DX_STEP) whether the grasp is reachable within 15 deg of vertical, at pawn height and at 0.65 king height, under the planner lift floor LIFT_FLOOR_DEG (-7 real arm, -55 spring fix).
dy > 0 = board away from the rail. Usage: python slide_scan.py BOARD DY DX_LO DX_HI DX_STEP [--b0mm 57]    -> SS json line: per square the dx lists (pawn, king)."""
import sys, os, json, importlib.util as u
from pathlib import Path
import numpy as np
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess"); sys.path.insert(0, ROOT + "/ik_chess/scripts")
if os.environ.get("LIFT_FLOOR_DEG"):
    from ik_chess import scene as _scene
    _scene.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.world import SimWorld
bi = int(sys.argv[1]); dy = float(sys.argv[2]); dx_lo, dx_hi, dx_st = [float(v) for v in sys.argv[3:6]]
ARM = os.environ.get("ARM", "ext:140,150")
if "--b0mm" in sys.argv:
    mm = float(sys.argv[sys.argv.index("--b0mm") + 1])
    for b_ in R.J["boards"]:
        if (b_["row"], b_["index"]) == (1, 0):
            hw = 4 * mm + b_["border_mm"]; b_.update(square_mm=mm, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
L, bd = R.rb.build(R.J, bi, None, arm=ARM)
w = SimWorld(L, seed=7, arm=ARM, offset_frac=0.0)
kin = w.kins[0]
hp, hk = L.piece_height("pawn"), 0.65 * L.piece_height("king")
SQ = [f + r for f in "abcdefgh" for r in "12345678"]
DXS = [dx_lo + i * dx_st for i in range(int(round((dx_hi - dx_lo) / dx_st)) + 1)]
dyw = (-dy if bd["row"] == 1 else dy) / 1000.0
pan = np.asarray(kin.pan_xy, float)
out = {s: dict(p=[], k=[]) for s in SQ}
for sq in SQ:
    for dx in DXS:
        xy = np.asarray(L.square_xy(sq), float) + np.array([-dx / 1000.0, dyw])
        d = float(np.linalg.norm(xy - pan))
        if d > 0.72 or d < 0.03:
            continue
        if R.tilt_needed(kin, L, xy, [hp]) <= 15.0:
            out[sq]["p"].append(dx)
            if R.tilt_needed(kin, L, xy, [hk]) <= 15.0:
                out[sq]["k"].append(dx)
print("SS", json.dumps(dict(board=bi, arm=ARM, lift_floor_deg=os.environ.get("LIFT_FLOOR_DEG", "-55"), dy_mm=dy, b0mm=("57" if "--b0mm" in sys.argv else ""), dxs=[DXS[0], DXS[-1], dx_st], reach=out)), flush=True)
