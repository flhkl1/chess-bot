"""The first solve whose iteration count differs between the numeric and the numba run (release-slide e2e4, solve call #1975): is the damped-LS iteration chaotic THERE, for the numeric solver itself? (#367 diagnosis)
Takes the recorded inputs of that call, solves them with the numeric solver exactly and with the seed perturbed by 1e-13 .. 1e-9 rad, and with numba; prints final errors and residual-evaluation counts.
usage: creep_probe.py RECORD.pkl INDEX     (RECORD.pkl: img_numeric_record.pkl of the imgplug plugin)"""
import os
import pickle
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
import numpy as np  # noqa: E402

from ik_chess import ik_numba as N  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

rec = pickle.load(open(sys.argv[1], "rb"))["solves"]
idx = int(sys.argv[2])
p, yaw, tilt, q0, qout, e, te, he, stack = rec[idx]
print(f"call #{idx} ({stack}): recorded numeric result err {e:.4e} m, tilt err {te:.3f}, heading err {he:.4f}", flush=True)
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
w.reset_arms()
kin = w.kins[0] if True else None
numeric = getattr(Kin, "solve_numeric", None) or Kin.solve
iters = 60


def run(fn, q0_):
    n0 = kin.n_res
    r = fn(kin, p, yaw, tilt, q0_, iters, 3e-4)
    return r, (kin.n_res - n0 - 1) // 6


for k in (0, 1):                                     # the recorded call may have been on robot 0 or 1: use the one that reproduces
    kin = w.kins[k]
    r, it = run(numeric, q0)
    print(f"robot {k}: numeric exact: err {r[1]:.4e}, tilt err {r[2]:.3f}, iterations {it}, |q - recorded| {np.abs(r[0] - qout).max():.2e}", flush=True)
    if abs(r[1] - e) < 1e-12:
        break
rng = np.random.default_rng(0)
print("numeric with the seed perturbed:", flush=True)
for amp in (1e-13, 1e-11, 1e-9):
    errs, its = [], []
    for _ in range(20):
        r, it = run(numeric, q0 + rng.uniform(-1, 1, len(q0)) * amp)
        errs.append(r[1])
        its.append(it)
    print(f"  amp {amp:g}: final err min {min(errs):.3e} median {np.median(errs):.3e} max {max(errs):.3e}; iterations min {min(its)} median {int(np.median(its))} max {max(its)}; converged (err < 3e-4) in {sum(1 for x in errs if x < 3e-4)} of 20", flush=True)
r, it = run(N.solve, q0)
print(f"numba exact: err {r[1]:.4e}, tilt err {r[2]:.3f}, iterations {it}, |q - numeric| {np.abs(r[0] - qout).max():.2e}", flush=True)
