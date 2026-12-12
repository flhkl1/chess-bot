"""Kin.solve's exact-key memo (arm._install_solve_memo, opt-in IK_SOLVE_CACHE=1; lossless IK speedup): a hit must be indistinguishable from a cold call, and nothing stale may ever come back.
Each test builds a Kin subclass, installs the memo on it (the module-level install reads the env at import) and compares with a plain Kin on the same model:
(a) a hit is bit-identical incl. n_res and the private MjData; (b) returned arrays are never shared with the memo; (c) a moved base / carriage misses; (d) a model edit misses;
(e) the LRU is bounded; (f) the same for IK_SOLVER=numba (skipped when numba is not installed). One world (about 1 GB): run through dibs / GitHub."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case  # noqa: E402
from simtest.runner import build  # noqa: E402

SEED = np.array([0.0, 0.2, 0.6, 1.0, 0.0])


@pytest.fixture(scope="module")
def world():
    w, _mo, _pl, _b = build(Case(seed=5, arm="extended", square=0.040))
    return w


def _rig(world, monkeypatch, solver=""):
    from ik_chess import arm
    monkeypatch.setenv("IK_SOLVE_CACHE", "1")
    monkeypatch.setenv("IK_SOLVER", solver)
    class K(arm.Kin):
        pass
    if solver == "numba":
        from ik_chess import ik_numba
        ik_numba.install(K)
    arm._install_solve_memo(K)
    assert "solve" in K.__dict__, "the memo was not installed"
    memo = K(world.m, world.meta, 0)
    class Plain(arm.Kin):
        pass
    if solver == "numba":
        ik_numba.install(Plain)
    cold = Plain(world.m, world.meta, 0)
    memo.p0 = cold.p0 = np.array([memo.pan_xy[0], memo.pan_xy[1] + 0.20, 0.07])
    return memo, cold


def _state(k):
    return k.d.qpos.tobytes(), k.d.xpos.tobytes(), k.d.xmat.tobytes(), k.d.site_xpos.tobytes()


def _solve(k, **kw):
    return k.solve(k.p0, 0.3, 5.0, SEED, iters=60, **kw)


@pytest.mark.parametrize("solver", ["", "numba"])
def test_a_hit_is_bit_identical_to_a_cold_call_including_side_effects(world, monkeypatch, solver):
    if solver == "numba":
        pytest.importorskip("numba")
    memo, cold = _rig(world, monkeypatch, solver)
    c0 = cold.n_res
    ref = _solve(cold)
    ref_state, ref_n = _state(cold), cold.n_res - c0
    first = _solve(memo)                                   # a miss: fills the memo
    memo.d.qpos[memo.qa[:5]] = 0.5                         # scramble the state a hit must restore
    mujoco.mj_kinematics(memo.m, memo.d)
    cold.d.qpos[cold.qa[:5]] = 0.5                         # the same scramble on the cold twin, then replay the cold call from it
    mujoco.mj_kinematics(cold.m, cold.d)
    ref = _solve(cold)
    ref_state = _state(cold)
    n1 = memo.n_res
    hit = _solve(memo)
    for a in (first, hit):
        assert a[0].tobytes() == ref[0].tobytes() and a[1:] == ref[1:]
    assert memo.n_res - n1 == ref_n, "a hit must add the same n_res (planner budgets)"
    assert _state(memo) == ref_state, "a hit left the MjData different from a cold call"
    assert len(memo._solve_cache) == 1


def test_a_returned_array_is_never_shared_with_the_memo(world, monkeypatch):
    memo, _ = _rig(world, monkeypatch)
    q1 = _solve(memo)[0]
    ref = q1.copy()
    q1[:] = 99.0
    q2 = _solve(memo)[0]
    assert q2.tobytes() == ref.tobytes()
    q2[:] = -99.0
    assert _solve(memo)[0].tobytes() == ref.tobytes()


def test_a_moved_base_or_carriage_misses(world, monkeypatch):
    memo, _ = _rig(world, monkeypatch)
    base = _solve(memo)
    old = memo.pan_xy.copy()
    memo.pan_xy = old + np.array([0.0, 0.01])
    moved = _solve(memo)
    memo.pan_xy = old
    assert len(memo._solve_cache) == 2
    assert moved[0].tobytes() != base[0].tobytes() or moved[1:] != base[1:]
    if memo.rail is not None:
        x0 = memo.rail_x
        memo.set_rail(x0 + 0.05)
        _solve(memo)
        memo.set_rail(x0)
        assert len(memo._solve_cache) == 3


def test_a_model_edit_misses(world, monkeypatch):
    memo, _ = _rig(world, monkeypatch)
    m = world.m
    base = _solve(memo)
    b = int(m.jnt_bodyid[int(np.where(m.jnt_qposadr == memo.qa[1])[0][0])])
    old = m.body_pos[b].copy()
    try:
        m.body_pos[b] = old + np.array([0.0, 0.0, 0.003])
        edited = _solve(memo)
        assert len(memo._solve_cache) == 2
    finally:
        m.body_pos[b] = old
    assert edited[0].tobytes() != base[0].tobytes() or edited[1:] != base[1:]
    again = _solve(memo)
    assert again[0].tobytes() == base[0].tobytes() and again[1:] == base[1:] and len(memo._solve_cache) == 2


def test_the_memo_is_bounded(world, monkeypatch):
    from ik_chess import arm
    memo, _ = _rig(world, monkeypatch)
    monkeypatch.setattr(arm, "SOLVE_CACHE_MAX", 3)
    for i in range(6):
        memo.solve(memo.p0 + np.array([0.001 * i, 0.0, 0.0]), 0.3, 5.0, SEED, iters=5)
    assert len(memo._solve_cache) == 3
