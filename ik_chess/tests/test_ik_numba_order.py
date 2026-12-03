"""#367: a numba run must not depend on what ran before it in the process. Found by the numba gate: in ONE process, the release-slide prelude e2e4 (long arm, 57 mm board, polyhaven_staunton, wrist mode, offset 10 %) played with the numeric
solver and then with numba FAILS the move ("jaw closed on nothing", 25697 solve calls, identical in two processes), while a second numba run, and a numba run in a fresh process, succeed and are bit-identical to each other
(7320 solve calls). This test states the requirement and is a strict xfail until the cause is found (scripts/repeat_numba.py, jobs 9318 9356 9357).
Run from ik_chess/ through dibs (three worlds, about 2.5 GB, 10 minutes): MUJOCO_GL=osmesa python -m pytest tests/test_ik_numba_order.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import gc
import hashlib
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]


def _play(solver):
    """-> (move ok, SHA-256 of every solve call with inputs and outputs, SHA-256 of the planned paths, executed-stream digest) of the release-slide e2e4 with `solver` as Kin.solve."""
    from ik_chess.arm import Kin
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.vision import Refiner
    from ik_chess.world import SimWorld
    from simtest import trace as T
    h = hashlib.sha256()
    saved = Kin.solve

    def wrapped(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        r = solver(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        h.update(np.asarray(p, float).tobytes() + np.float64(yaw_j).tobytes() + np.float64(tilt_deg).tobytes() + np.asarray(q0, float).tobytes() + np.asarray(r[0], float).tobytes()
                 + np.float64(r[1]).tobytes() + np.float64(r[2]).tobytes() + np.float64(r[3]).tobytes())
        return r
    Kin.solve = wrapped
    try:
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
        r, _ = pl.play_with_retries(b, chess.Move.from_uci("e2e4"), 3)
        out = (bool(r.ok), h.hexdigest(), hashlib.sha256(repr([(d["robot"], d["kind"], d["pts"]) for d in sink]).encode()).hexdigest(), tr.digest())
    finally:
        Kin.solve = saved
    del w, mos, pl, tr
    gc.collect()
    return out


@pytest.mark.xfail(strict=True, reason="#367: a numba run that follows a numeric-solver run in the same process fails the release-slide e2e4 (cause not found yet)")
def test_numba_after_the_numeric_solver_in_one_process_equals_numba_alone():
    from ik_chess import ik_numba as N
    from ik_chess.arm import Kin
    numeric = getattr(Kin, "solve_numeric", None) or Kin.solve
    first = _play(numeric)
    after_fd = _play(N.solve)
    after_numba = _play(N.solve)
    print(f"\nfd: ok {first[0]} {first[1][:12]} | numba after fd: ok {after_fd[0]} {after_fd[1][:12]} | numba after numba: ok {after_numba[0]} {after_numba[1][:12]}", flush=True)
    assert after_fd == after_numba, f"numba after the numeric solver: ok {after_fd[0]}, solve calls {after_fd[1][:12]}; numba after numba: ok {after_numba[0]}, solve calls {after_numba[1][:12]}"


def test_probe_numba_alone_under_pytest():
    """Diagnostic (prints only): the same move with numba as the only solver of the process, under pytest's conftest (seeds, gc after each test)."""
    from ik_chess import ik_numba as N
    r = _play(N.solve)
    print(f"\nnumba alone under pytest: ok {r[0]} solve-call hash {r[1][:12]} planned {r[2][:12]} stream {r[3][:12]}", flush=True)
