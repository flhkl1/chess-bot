"""#454 row 1 / #345: the rail station layout (B-wood, fixed carriage per board) with the planner's shoulder-lift floor as a parameter (LIFT_FLOOR_DEG: -55 = the sim default, -7 = Jack's real arm, docs/DEC3.md).
Kinematic scan (reach-only, NOT a claim): for one board (reach_bwood board index; --b0mm 57 for the 57 mm board in spot 0) and every (station dx, board offset dy) of a grid, are all 64 squares graspable within 15 deg of vertical
(pawn and king grasp heights, reach_bwood.tilt_needed)? dy > 0 = board away from the rail. Early exit on the first square that fails (the hardest squares first). Prints RS json lines.
Usage: python rail_scan.py BOARD DX_LO DX_HI DX_STEP DY_LO DY_HI DY_STEP [--b0mm 57]   (mm)"""
import sys, os, json, importlib.util as u
from pathlib import Path
import numpy as np
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess"); sys.path.insert(0, ROOT + "/ik_chess/scripts")
if os.environ.get("LIFT_FLOOR_DEG"):
    from ik_chess import scene as _scene
    _scene.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
bi = int(sys.argv[1]); dx_lo, dx_hi, dx_st, dy_lo, dy_hi, dy_st = [float(v) for v in sys.argv[2:8]]
if "--b0mm" in sys.argv:
    mm = float(sys.argv[sys.argv.index("--b0mm") + 1])
    for b_ in R.J["boards"]:
        if (b_["row"], b_["index"]) == (1, 0):
            hw = 4 * mm + b_["border_mm"]; b_.update(square_mm=mm, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
w, L, bd = R.make(bi)
kin = w.kins[0]
hh = [L.piece_height("pawn"), 0.65 * L.piece_height("king")]
SQ = [f + r for f in "abcdefgh" for r in "12345678"]
ORDER = sorted(SQ, key=lambda s: -float(np.linalg.norm(np.asarray(L.square_xy(s), float) - np.asarray(kin.pan_xy))))      # farthest first, then the rest (the nearest ones fail first under a high floor: put both ends first)
ORDER = [s for pair in zip(ORDER, ORDER[::-1]) for s in pair][:64]
seen = []
for s in ORDER:
    if s not in seen:
        seen.append(s)
ORDER = seen + [s for s in SQ if s not in seen]


def frange(a, c, s):
    return [a + i * s for i in range(int(round((c - a) / s)) + 1)]


for dy in frange(dy_lo, dy_hi, dy_st):
    for dx in frange(dx_lo, dx_hi, dx_st):
        bad = []
        for sq in ORDER:
            xy = np.asarray(L.square_xy(sq), float) + np.array([-dx / 1000.0, (dy if bd["row"] == 1 else -dy) / 1000.0 * -1.0])
            n = R.tilt_needed(kin, L, xy, hh)
            if n > 15.0:
                bad.append((sq, n)); break
        full = None
        if not bad:
            full = True
        print("RS", json.dumps(dict(board=bi, b0mm=(mm if "--b0mm" in sys.argv else None), lift_floor_deg=os.environ.get("LIFT_FLOOR_DEG", "-55"), dx_mm=dx, dy_mm=dy, all64_ok=bool(full), first_bad=bad[:1])), flush=True)
