"""#345: camera-mast VIEW check (docs/SIMUL_RAIL_OPTION_C.md, PR #463 f37a3a32): the 4 board cameras (2 stereo pairs) on the mast that rides the carriage. With the arm in its FORWARD park pose (the stock rest, w.reset_arms(); never sideways), cast rays from each
camera to 18 test points on the station's board and report which are blocked (by the arm, the chain loop, the mast or anything else the first ray hit is) and by what. Cameras (plate coordinates, mm, origin = plate centre, +x forward): x = -265 and -115, y = +-30, z = 700 (lens centre; the ray starts at the bottom of the 30 x 30 x 25 body).
Test points (18): the 4 playing-area corners, the 4 corners of the border, the 4 playing-edge midpoints, the 4 border-edge midpoints, the board centre and the centre of the far rank.
Usage: python view_check.py BOARD DX_MM DY_MM [--b0mm 57]      (env MAST=1 and CHAIN_LOOP_MM are read by rail_bwood.build; LIFT_FLOOR_DEG)"""
import sys, os, json, importlib.util as u
from pathlib import Path
import numpy as np
import mujoco
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess"); sys.path.insert(0, ROOT + "/ik_chess/scripts")
bi, DXM, DYM = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
os.environ["CHAIN_DX_MM"] = str(DXM); os.environ.setdefault("MAST", "1")
if os.environ.get("LIFT_FLOOR_DEG"):
    from ik_chess import scene as _scene
    _scene.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.world import SimWorld
if "--b0mm" in sys.argv:
    mm = float(sys.argv[sys.argv.index("--b0mm") + 1])
    for b_ in R.J["boards"]:
        if (b_["row"], b_["index"]) == (1, 0):
            hw = 4 * mm + b_["border_mm"]; b_.update(square_mm=mm, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
L, bd = R.rb.build(R.J, bi)
if DYM:
    x, y, th = L.robots[0]; L = L.with_(robots=((x, y + (DYM if bd["row"] == 1 else -DYM) / 1000.0, th),))
w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
b = chess.Board(None)
b.set_piece_at(chess.A1, chess.Piece(chess.PAWN, chess.WHITE))
w.setup(chess.Board())          # the full start position on the board: pieces are occluders too
w.reset_arms(); w.set_rail(0, DXM / 1000.0)
if os.environ.get("VC_EMPTY") == "1":            # pieces away (below the table): only the arm, the chain loop and the mast can block a ray (the manual's test rays are on an empty board)
    for nm in w.names:
        ad = w.qadr[nm]; w.d.qpos[ad:ad + 3] = [5.0, 5.0, -5.0]
mujoco.mj_forward(w.m, w.d)
m, d = w.m, w.d
pan = np.asarray(w.kins[0].pan_xy, float)
xc = pan[0] - 0.048                                                   # plate centre (the pan axis is 48 mm ahead of it)
yc = float(R.J["table"]["y1"]) / 2 * 0.001                            # beam line
cams = [("x-365,y+75", xc - 0.365, yc + 0.075), ("x-215,y+75", xc - 0.215, yc + 0.075), ("x-365,y-75", xc - 0.365, yc - 0.075), ("x-215,y-75", xc - 0.215, yc - 0.075)]
sq = L.square
c = np.asarray(L.center, float)
top = float(L.board_top)
ex = lambda s: np.asarray(L.square_xy(s), float)
pts = {}
a1, h1, a8, h8 = ex("a1"), ex("h1"), ex("a8"), ex("h8")
half = sq / 2
pc = [a1, h1, a8, h8]
ctr = (a1 + h8) / 2
for k, p in zip(("a1", "h1", "a8", "h8"), pc):                         # playing-area corners = square centres pushed out by half a square
    pts["play_" + k] = p + (p - ctr) / np.linalg.norm(p - ctr) * half * np.sqrt(2)
for k, p in zip(("a1", "h1", "a8", "h8"), pc):                         # border corners
    pts["border_" + k] = p + (p - ctr) / np.linalg.norm(p - ctr) * (half * np.sqrt(2) + L.border * np.sqrt(2))
mids = {"near": (a1 + h1) / 2, "far": (a8 + h8) / 2, "left": (a1 + a8) / 2, "right": (h1 + h8) / 2}
for k, p in mids.items():
    pts["play_" + k] = p + (p - ctr) / np.linalg.norm(p - ctr) * half
    pts["border_" + k] = p + (p - ctr) / np.linalg.norm(p - ctr) * (half + L.border)
pts["centre"] = ctr
pts["far_rank_centre"] = (a8 + h8) / 2
assert len(pts) == 18, len(pts)
res = []
vec = np.zeros(3); geomid = np.zeros(1, dtype=np.int32)
for cname, cx, cy in cams:
    p0 = np.array([cx, cy, 0.700 - 0.0125 - 0.002])
    blocked = []
    for name, xy in pts.items():
        tgt = np.array([xy[0], xy[1], top + float(os.environ.get("VC_Z_MM", "2")) * 0.001])        # VC_Z_MM = 37: the tallest piece top
        v = tgt - p0; dist = float(np.linalg.norm(v)); v = v / dist
        dd = mujoco.mj_ray(m, d, p0, v, None, 1, -1, geomid)
        if dd >= 0 and dd < dist - 0.003:
            g = int(geomid[0]); blocked.append((name, round(dd * 1000), (m.geom(g).name or m.body(m.geom_bodyid[g]).name)))
    res.append(dict(camera=cname, blocked=len(blocked), of=18, who=blocked))
print("VC", json.dumps(dict(board=bi, dx_mm=DXM, dy_mm=DYM, mast=os.environ.get("MAST") == "1", chain_loop_mm=os.environ.get("CHAIN_LOOP_MM"), arm_pose="stock rest (forward, folded)", cameras=res)), flush=True)