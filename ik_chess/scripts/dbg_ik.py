import sys, pickle, numpy as np, chess
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.world import SimWorld
st = pickle.load(open(sys.argv[1] + ".state.pkl", "rb"))
L = layout_for(default_square("long"), "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True); w.reset_arms()
mos = [Skills(w, k) for k in range(2)]; pl = Player(w, mos, "oracle"); pl.reset(chess.Board()); pl.restore(st["ck"])
kin = w.kins[1]; mo = mos[1]
print("pan axis", L.robot_pan_axis(1), "reach envelope probe at z=0.19:")
seed = np.array([0.5, -0.4, 0.4, 1.5, -0.7])
for p in ([-0.082, 0.555, 0.195], [-0.034, 0.572, 0.18], [-0.034, 0.60, 0.19], [-0.034, 0.55, 0.12]):
    best = None
    for tilt in (-30, -15, 0, 15, 30, 45, 60):
        for yaw in np.deg2rad([-150, -100, -50, 0, 50]):
            for sd in (seed, np.array([0.0, 0.2, 0.6, 1.0, 0.0]), np.array([0.8, -0.4, 0.5, 1.5, 0.0])):
                q, e, te, he = kin.solve(p, yaw, tilt, sd, iters=80)
                if best is None or e < best[0]: best = (e, tilt, np.degrees(yaw), te)
    print(p, "best pos err mm %.1f at tilt %d yaw %d (tilt err %.1f)" % (best[0] * 1000, best[1], best[2], best[3]))
