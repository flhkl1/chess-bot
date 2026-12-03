"""Does the executor's smoothing spline (traj._spline: scipy UnivariateSpline, s = n, adaptive knots) amplify tiny waypoint differences? (#367 / #409 diagnosis)
Plays the release-slide prelude e2e4 (long arm, osmesa, numeric solver), records every _spline(S, Q, tight) construction, then for each one perturbs the waypoints by 1e-12 rad (3 random draws) and reports the knot count change and the
largest difference of the commanded joint stream (dense samples) per rad of perturbation.
usage: spline_amp.py [AMP=1e-12]"""
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

from ik_chess import traj  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

AMP = float(sys.argv[1]) if len(sys.argv) > 1 else 1e-12
REC = []
orig_init = traj._spline.__init__


def init(self, S, Q, jitter=None, tight=None):
    REC.append((np.array(S, float), np.array(Q, float), None if tight is None else np.array(tight, bool)))
    orig_init(self, S, Q, jitter=jitter, tight=tight)


traj._spline.__init__ = init
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
pl.adjust = True
b = chess.Board()
pl.reset(b)
r, _ = pl.play_with_retries(b, chess.Move.from_uci("e2e4"), 3)
traj._spline.__init__ = orig_init
print(f"move ok {r.ok}; recorded {len(REC)} spline constructions", flush=True)
rng = np.random.default_rng(0)
rows = []
for idx, (S, Q, tight) in enumerate(REC):
    if len(S) <= 3:
        continue
    sp0 = traj._spline(S, Q, tight=tight)
    kn0 = [len(f.get_knots()) for f in sp0.sp[:5]]
    ss = np.linspace(0, S[-1], max(200, int(S[-1] / 0.005)))
    y0 = sp0(ss)[:, :5]
    worst, knot_changes = 0.0, 0
    for _ in range(3):
        Q1 = Q + rng.uniform(-1, 1, Q.shape) * AMP
        Q1[0] = Q[0]
        sp1 = traj._spline(S, Q1, tight=tight)
        kn1 = [len(f.get_knots()) for f in sp1.sp[:5]]
        knot_changes += int(kn0 != kn1)
        worst = max(worst, float(np.abs(sp1(ss)[:, :5] - y0).max()))
    rows.append((idx, len(S), kn0, worst / AMP, knot_changes))
amp = np.array([r[3] for r in rows])
print(f"{len(rows)} splines with more than 3 waypoints; perturbation {AMP:g} rad; amplification (max stream change / perturbation): median {np.median(amp):.2f}, p90 {np.percentile(amp, 90):.2f}, p99 {np.percentile(amp, 99):.2f}, max {amp.max():.2f}", flush=True)
print(f"splines whose KNOT SET changed under the perturbation in at least one of 3 draws: {sum(1 for r in rows if r[4] > 0)}", flush=True)
for r in sorted(rows, key=lambda r: -r[3])[:8]:
    print(f"  spline #{r[0]}: {r[1]} waypoints, knots per joint {r[2]}, amplification {r[3]:.3g}, knot-set changes {r[4]} of 3", flush=True)
