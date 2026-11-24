"""Why is an executed (smoothed) path refused? Restores the cached prelude of a release_cases CASE (run it once with --cache), plays the move, and when run_mj refuses
a path prints where the plan and the executed stream differ: the waypoints, the gripper column, and the closest piece in each.
python dbg_refuse.py CASE [--seed N] [--offset F]"""
import sys, pickle
from pathlib import Path
import chess, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from release_cases import CASES
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld
from ik_chess.arm import Servo, TorqueInfeasible
a = sys.argv[1:]
cname = a[0]
seed = int(a[a.index("--seed") + 1]) if "--seed" in a else 7
offset = float(a[a.index("--offset") + 1]) if "--offset" in a else 0.10
fen, pre, mvu = CASES[cname]
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=seed, arm="long", offset_frac=offset, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k, log=print) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=seed))
pl.adjust = True
b = chess.Board(fen) if fen else chess.Board()
pl.reset(b)
pl.restore(pickle.load(open(Path.home() / ".cache/claude-scratch/release" / f"prelude_{cname}_{seed}_{offset}.pkl", "rb")))
for u in pre:
    b.push(chess.Move.from_uci(u))
orig = Servo.run_mj
def wrapped(self, Q6, *args, **kw):
    q0 = self.q_cmd.copy()
    try:
        return orig(self, Q6, *args, **kw)
    except TorqueInfeasible as e:
        print("REFUSED:", e)
        mo = mos[self.k]
        pts = np.vstack([q0[None], np.asarray(Q6, float)])
        np.savez(Path.home() / ".cache/claude-scratch/release/refused_pts.npz", pts=np.vstack([q0[None], np.asarray(Q6, float)]))
        print("kind", mo._kind, "held", mo.held, "focus", mo.focus, "n waypoints", len(pts))
        print("g column (first 12 / last 6):", np.round(pts[:12, 5], 3), np.round(pts[-6:, 5], 3))
        from ik_chess.traj import _spline
        dq = np.abs(np.diff(pts, axis=0))
        S = np.concatenate([[0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])
        ss = np.linspace(0, S[-1], int(max(60, min(400, S[-1] / 0.01))))
        lin = np.stack([np.interp(ss, S, pts[:, j]) for j in range(pts.shape[1])], -1)
        ig = (mo.focus,) if mo.focus else ()
        from scipy.interpolate import PchipInterpolator
        tcpz = lambda q: float(mo.kin.fk(q[:5])[0][2]) - w.L.board_top
        print("waypoint S:", np.round(S[:10], 3), "TCP z above board (mm):", [round(1000 * tcpz(q), 1) for q in pts[:10]])
        print("S step median", float(np.median(np.diff(S))), "total", float(S[-1]), "ss step", float(ss[1] - ss[0]))
        for nm, f in (("lin", lambda s: lin), ("spline", lambda s: _spline(S, pts)(s)), ("pchip", lambda s: PchipInterpolator(S, pts, axis=0)(s))):
            print(nm, "TCP z first 12 samples (mm):", [round(1000 * tcpz(q), 1) for q in f(ss)[:12]])
            qq = f(ss)
            ds = [mo.cl.min_dist(q, mo.held, mo.rel, ignore=ig, detail=True) for q in qq]
            i = int(np.argmin([d for d, _ in ds]))
            print(nm, "min", round(ds[i][0] * 1000, 2), "at", i, "who", ds[i][1], "first 8 samples", [round(d * 1000, 1) for d, _ in ds[:8]])
        raise
Servo.run_mj = wrapped
r = pl.play(b, chess.Move.from_uci(mvu))
print("RESULT", r.ok, r.phase, r.why, r.err_king_mm, r.err_rook_mm)
