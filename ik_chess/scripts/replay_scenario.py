"""Replay every Kin.solve call of the release-slide scenario (tests/test_release_slide.py prelude e2e4) recorded with the NUMERIC solver through the numba solver, call by call on the same inputs (#367 diagnosis):
acceptance flips, the distribution of the joint differences, and the calls with the largest differences (inputs, outputs, calling method).
usage: replay_scenario.py [UCI=e2e4]"""
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

from ik_chess import ik_numba as N  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

uci = sys.argv[1] if len(sys.argv) > 1 else "e2e4"
NUMERIC = getattr(Kin, "solve_numeric", None) or Kin.solve
rec = []


def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
    r = NUMERIC(kin, p, yaw_j, tilt_deg, q0, iters, tol)
    rec.append((w.kins.index(kin), np.array(p, float), float(yaw_j), float(tilt_deg), np.array(q0, float), iters, tol, (np.array(r[0]), r[1], r[2], r[3]), sys._getframe(1).f_code.co_name))
    return r


Kin.solve = solve
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
pl.adjust = True
b = chess.Board()
pl.reset(b)
r, _ = pl.play_with_retries(b, chess.Move.from_uci(uci), 3)
Kin.solve = NUMERIC
print("numeric run ok", r.ok, "calls", len(rec), flush=True)
acc = lambda e: e[1] < 6e-4 and e[2] < 2.0 and abs(e[3]) < 0.07
flips, diffs = [], []
for i, (k, p, y, t, q0, it, tol, base, caller) in enumerate(rec):
    o = N.solve(w.kins[k], p, y, t, q0, it, tol)
    d = float(np.abs(o[0] - base[0]).max())
    diffs.append(d)
    if acc(o) != acc(base):
        flips.append((i, caller, base[1:], o[1:]))
diffs = np.array(diffs)
print(f"calls {len(rec)}; acceptance flips {len(flips)}; joint diff: median {np.median(diffs):.2e} p99 {np.percentile(diffs, 99):.2e} max {diffs.max():.2e}; calls with diff > 1e-9: {(diffs > 1e-9).sum()}, > 1e-6: {(diffs > 1e-6).sum()}, > 1e-3: {(diffs > 1e-3).sum()}", flush=True)
for i, caller, a, o in flips[:10]:
    print(f"  FLIP call {i} {caller}: numeric (e,te,he)=({a[0]:.2e},{a[1]:.3f},{a[2]:.3f}) numba ({o[0]:.2e},{o[1]:.3f},{o[2]:.3f})", flush=True)
for i in np.argsort(-diffs)[:8]:
    k, p, y, t, q0, it, tol, base, caller = rec[i]
    print(f"  LARGEST diff {diffs[i]:.2e} call {i} {caller} iters {it} numeric err ({base[1]:.2e},{base[2]:.3f},{base[3]:.3f}) accepted {acc(base)}", flush=True)
