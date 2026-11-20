"""Re-run one recorded wrist look (issue #112): python t_wrist_look.py TRACE.npz PIECE SQ OUTDIR [--nth -1] [--seed 7 ...]
Finds the PIECE's j'adoube on SQ (the nth announce, -1 = the last), sets the world to the end of its approach segments (the hover), runs WristLocator.locate at the
believed centre and saves overview PNGs: the rendered frame, the piece mask, and the footprint hull at the estimate and at the true position, with the scores."""
import json, sys
from pathlib import Path
import cv2, mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.world import SimWorld
from ik_chess.vision import WristLocator, Refiner, project, piece_mask
def opt(n, d): return type(d)(sys.argv[sys.argv.index(n) + 1]) if n in sys.argv else d
z = np.load(sys.argv[1], allow_pickle=True); piece, sq, out = sys.argv[2], sys.argv[3], Path(sys.argv[4]); out.mkdir(parents=True, exist_ok=True)
arm, ps, bd, sd, off, nth = opt("--arm", "long"), opt("--piece-set", "polyhaven_staunton"), opt("--border", 0.025), opt("--seed", 7), opt("--offset", 0.1), opt("--nth", -1)
L = layout_for(default_square(arm), arm, two_robots=True, border=bd, piece_set=ps)
w = SimWorld(L, seed=sd, arm=arm, offset_frac=off, knight_tidy=True)
q = z["q"]; ev = json.loads(str(z["events"])); plans = json.loads(str(z["plan"]))
anns = [e for e in ev if e["piece"] == piece and e["sq"] == sq and e["type"] == "announce"]
fa = anns[nth]["frame"]
gr = min([e["frame"] for e in ev if e["piece"] == piece and e["type"] == "grasp" and e["frame"] >= fa] or [10**9])
segs = [p for p in plans if p["robot"] == 1 and p["kind"] == "approach" and p["f0"] >= fa and p["f1"] <= gr]
frames = sorted({s["f1"] for s in segs})[:3] or [fa]
loc = Refiner(w, 0.0, 0.0, seed=sd).loc[1]
typ = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}[w.typ[piece]]
c = L.square_xy(sq)
print(f"{piece} on {sq}: announce {fa}, grasp {gr}, approach ends at frames {frames}, wrist camera {loc.cam}")
for f in frames:
    w.d.qpos[:] = q[min(f, len(q) - 1)]; mujoco.mj_forward(w.m, w.d)
    true = w.pos(piece)[:2]
    est, sc = loc.locate(typ, bool(w.white[piece]), c)
    est2, sc2 = loc.locate(typ, bool(w.white[piece]), true)
    img, mask = loc.last["img"], loc.last["mask"]
    R, t = loc._estimated_pose()
    base = loc._hull_points(typ, None, np.zeros(2), L.board_top)
    vis = img.copy()
    for xy, col in ((true, (0, 255, 0)), (est, (255, 0, 0))):
        px, zz = project(base + np.array([xy[0], xy[1], 0.0]), R, t, loc.fovy, loc.size)
        cv2.polylines(vis, [cv2.convexHull(px.astype(np.float32)).astype(np.int32)], True, col, 2)
    m3 = np.dstack([mask * 255] * 3).astype(np.uint8)
    cv2.imwrite(str(out / f"{piece}_{sq}_f{f}.png"), cv2.cvtColor(np.hstack([vis, m3]), cv2.COLOR_RGB2BGR))
    px0, z0 = project(base + np.array([true[0], true[1], 0.0]), R, t, loc.fovy, loc.size)
    print(f"frame {f}: guess=centre -> score {sc:.2f}, est err {np.linalg.norm(est - true) * 1000:.2f} mm | guess=true -> score {sc2:.2f}, est err {np.linalg.norm(est2 - true) * 1000:.2f} mm | "
          f"mask coverage of footprint {float(mask[cv2.fillConvexPoly(np.zeros(mask.shape, np.uint8), cv2.convexHull(px0.astype(np.float32)).astype(np.int32), 1).astype(bool)].mean()):.2f}; "
          f"footprint pixel extent u {px0[:,0].min():.0f}..{px0[:,0].max():.0f} v {px0[:,1].min():.0f}..{px0[:,1].max():.0f} of {loc.size}; mask total {float(mask.mean()):.2f}")
