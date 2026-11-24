"""Maximum reachable TCP height (IK only, no collisions) above the near-base castling squares, per tilt, for the white robot (robot 1),
long arm, 57 mm board. Needed: king top + 10 mm + grasp height of the low-gripped rook.   python reach_height.py [gap_m] [border_m]"""
import sys, json, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
gap = float(sys.argv[1]) if len(sys.argv) > 1 else None
bd = float(sys.argv[2]) if len(sys.argv) > 2 else 0.025
L = layout_for(0.057, "long", border=bd, two_robots=True, piece_set="polyhaven_staunton", **({"near_gap": gap} if gap else {}))
w = SimWorld(L, seed=1, arm="long")
kin = w.kins[1]
kh = 0.0630 * L.piece_scale
print(f"gap {L.center[1]-4*L.square-L.border - L.robot_pan_axis(0)[1]+0.0:.3f} border {bd}  king height {kh*1000:.0f} mm; need TCP z >= board {L.board_top*1000:.1f} + king {kh*1000:.0f} + 10 + rook grasp 26..36 = {(L.board_top+kh+0.010+0.026)*1000:.0f}..{(L.board_top+kh+0.010+0.036)*1000:.0f} mm abs")
seeds = [np.array(s) for s in ([0.0, -0.5, 0.5, 1.5, 0.0], [0.5, -0.6, 0.6, 1.5, 0.0], [-0.5, -0.6, 0.6, 1.5, 0.0], [0.0, 0.2, 0.6, 1.0, 0.0], [0.0, -0.9, 1.0, 1.2, 0.0], [0.0, 0.5, 0.3, 0.8, 0.0])]
res = {}
for sq in ("d1", "e1", "f1", "g1", "h1", "a1", "b1", "c1"):
    xy = L.square_xy(sq)
    row = {}
    for tilt in (0, 15, 30, 45, 60, -15, -30):
        best = None
        for z in np.arange(0.10, 0.40, 0.01):
            ok = False
            for yaw in np.deg2rad(range(0, 360, 45)):
                for sd in seeds:
                    q, e, te, he = kin.solve([xy[0], xy[1], z], yaw, tilt, sd, iters=60)
                    if e < 1e-3 and te < 2.0:
                        ok = True; break
                if ok: break
            if ok: best = z
        row[tilt] = None if best is None else round(best * 1000)
    res[sq] = row
    print(sq, "max TCP z (mm abs) by tilt:", row, flush=True)
json.dump(res, open(Path(__file__).resolve().parents[2] / "results" / "ik_chess" / "reach_height_castling.json", "w"), indent=1)
