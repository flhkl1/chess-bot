"""Repeatability of a planned move under the chosen IK solver (#367): plays the release-slide prelude (tests/test_release_slide.py: long arm, 57 mm board, polyhaven_staunton, wrist mode, offset 10 %) N times in ONE process
(fresh world each time) and prints, per run, SHA-256 hashes of (a) every Kin.solve call with its inputs and outputs, (b) the planned TCP polylines (plan_sink), (c) the executed commanded stream (simtest trace), plus the result.
Run twice as separate processes with the same PYTHONHASHSEED to compare across processes. The solver is whatever IK_SOLVER selects (numba: IK_SOLVER=numba, fd: unset).
usage: repeat_numba.py UCI N"""
import gc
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
logs = []
GC_MODE = os.environ.get("GC_MODE", "")          # "off": gc.disable() for the whole process; "often": a full gc.collect() every 200 solve calls (does the plan depend on WHEN garbage is collected?)
if GC_MODE == "off":
    gc.disable()
print("GC_MODE", GC_MODE or "default", flush=True)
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
        if GC_MODE == "often" and count[0] % 200 == 0:
            gc.collect()
        calls_log.append((np.array(p, float), float(yaw_j), float(tilt_deg), np.array(q0, float), np.array(r[0], float), r[1], r[2], r[3], kin.n_res, "<-".join(sys._getframe(k).f_code.co_name for k in range(1, 9) if sys._getframe(k) is not None)))
        return r
    calls_log = []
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
    tr = None if os.environ.get("NO_TRACE") else T.attach(w, mos, 3, pl)          # NO_TRACE=1: no per-tick clearance sampling (the trace calls the planner's Clearance, which counts into Motion._work)
    r, _ = pl.play_with_retries(b, chess.Move.from_uci(uci), 3)
    Kin.solve = inner
    h_plan = hashlib.sha256(repr([(d["robot"], d["kind"], d["pts"]) for d in sink]).encode()).hexdigest()[:16]
    print(f"run {run} [{ORDER[run] or 'env'}]: ok {r.ok} {'' if r.ok else str(getattr(r, 'why', ''))[:70]} | solve calls {count[0]} hash {h_solve.hexdigest()[:16]} | planned paths {len(sink)} hash {h_plan} | executed stream ticks {len(tr.t) if tr else 'n/a'} digest {tr.digest()[:16] if tr else 'n/a'}", flush=True)
    rng_ = np.random.default_rng(0)
    qs_ = [_A.LO + (_A.HI - _A.LO) * rng_.uniform(0, 1, 5) for _ in range(20)]
    for k_, kin_ in enumerate(w.kins):          # is the compiled forward kinematics still equal to MuJoCo's at the END of the run (constants cached at the first solve of this world)?
        cached = getattr(kin_, "_nb_const", None)
        e_cached = _N.check_fk(kin_, qs_, consts=cached)[0] if cached is not None else None
        kin_._nb_const = None
        e_fresh = _N.check_fk(kin_, qs_)[0]
        print(f"  run {run} kin {k_}: cached constants {'none (numba not used on this kin)' if e_cached is None else f'{e_cached:.2e}'}, fresh constants {e_fresh:.2e}", flush=True)
    logs.append((ORDER[run] or "env", calls_log))
    for j in range(run):                                  # the last earlier run with the same solver: where do the two first differ?
        if logs[j][0] == logs[run][0]:
            prev = j
    if run and any(logs[j][0] == logs[run][0] for j in range(run)):
        A_, B_ = logs[prev][1], logs[run][1]
        for i in range(min(len(A_), len(B_))):
            a_, b_ = A_[i], B_[i]
            same = all(np.array_equal(x, y) if isinstance(x, np.ndarray) else x == y for x, y in zip(a_[:8], b_[:8]))
            if not same or a_[8] != b_[8]:
                print(f"  first difference between run {prev} and run {run} (same solver {logs[run][0]}) at solve call #{i}: input diff {max(np.abs(a_[0] - b_[0]).max(), np.abs(a_[3] - b_[3]).max()):.3e}, output diff {np.abs(a_[4] - b_[4]).max():.3e}, n_res {a_[8]} vs {b_[8]}; stack A {a_[9]} | stack B {b_[9]}", flush=True)
                if i:
                    print(f"    previous call #{i - 1}: n_res {A_[i-1][8]} vs {B_[i-1][8]}, stack {A_[i-1][9]}", flush=True)
                break
        else:
            print(f"  runs {prev} and {run} have identical solve-call logs over {min(len(A_), len(B_))} calls", flush=True)
    del w, mos, pl, tr, sink
