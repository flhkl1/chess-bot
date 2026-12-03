"""Repeatability of a planned move under the chosen IK solver (#367): plays the release-slide prelude (tests/test_release_slide.py: long arm, 57 mm board, polyhaven_staunton, wrist mode, offset 10 %) N times in ONE process
(fresh world each time) and prints, per run, SHA-256 hashes of (a) every Kin.solve call with its inputs and outputs, (b) the planned TCP polylines (plan_sink), (c) the executed commanded stream (simtest trace), plus the result.
Run twice as separate processes with the same PYTHONHASHSEED to compare across processes. The solver is whatever IK_SOLVER selects (numba: IK_SOLVER=numba, fd: unset).
usage: repeat_numba.py UCI N"""
import hashlib
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

from ik_chess.arm import Kin  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from simtest import trace as T  # noqa: E402

uci, n_runs = sys.argv[1], int(sys.argv[2])
ORDER = sys.argv[3].split(",") if len(sys.argv) > 3 else [""] * n_runs          # e.g. fd,numba,numba: the solver of each run ("" = whatever IK_SOLVER selected)
from ik_chess import ik_numba as _N  # noqa: E402
_NUMERIC = getattr(Kin, "solve_numeric", None) or Kin.solve
inner = Kin.solve
print("solver:", inner.__module__ + "." + inner.__qualname__, "IK_SOLVER=" + os.environ.get("IK_SOLVER", ""), "NUMBA_NUM_THREADS=" + os.environ.get("NUMBA_NUM_THREADS", ""), flush=True)
for run in range(n_runs):
    if ORDER[run]:
        inner = {"fd": _NUMERIC, "numba": _N.solve}[ORDER[run]]
        Kin.solve = inner
    h_solve = hashlib.sha256()
    count = [0]
    from ik_chess import arm as _A
    from ik_chess import scene as _S
    print(f"  state before run {run}: LO {hashlib.sha256(_A.LO.tobytes()).hexdigest()[:8]} HI {hashlib.sha256(_A.HI.tobytes()).hexdigest()[:8]} HOME_Q {hashlib.sha256(np.asarray(_A.HOME_Q).tobytes()).hexdigest()[:8]} HOME_FIXED {_A.HOME_FIXED} "
          f"JOINT_RANGE {hashlib.sha256(repr(sorted((k, tuple(v)) for k, v in _S.JOINT_RANGE.items())).encode()).hexdigest()[:8]}", flush=True)

    def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        r = inner(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        h_solve.update(np.asarray(p, float).tobytes() + np.float64(yaw_j).tobytes() + np.float64(tilt_deg).tobytes() + np.asarray(q0, float).tobytes() + np.asarray(r[0], float).tobytes()
                       + np.float64(r[1]).tobytes() + np.float64(r[2]).tobytes() + np.float64(r[3]).tobytes())
        count[0] += 1
        return r
    Kin.solve = solve
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    sink = []
    for m in mos:
        m.plan_sink = sink.append
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    tr = T.attach(w, mos, 3, pl)
    r, _ = pl.play_with_retries(b, chess.Move.from_uci(uci), 3)
    Kin.solve = inner
    h_plan = hashlib.sha256(repr([(d["robot"], d["kind"], d["pts"]) for d in sink]).encode()).hexdigest()[:16]
    print(f"run {run} [{ORDER[run] or 'env'}]: ok {r.ok} {'' if r.ok else str(getattr(r, 'why', ''))[:70]} | solve calls {count[0]} hash {h_solve.hexdigest()[:16]} | planned paths {len(sink)} hash {h_plan} | executed stream ticks {len(tr.t)} digest {tr.digest()[:16]}", flush=True)
    del w, mos, pl, tr, sink
