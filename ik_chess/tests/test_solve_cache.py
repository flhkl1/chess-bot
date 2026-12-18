"""Kin.solve's exact-key memo (lossless test-speed lever): a hit must be indistinguishable from a cold call, and nothing stale may ever come back.
(a) same arguments, different base pose / carriage -> a miss with a different result; (b) same arguments after a model edit -> a miss; (c) a hit returns bit-identical results and leaves
n_res and the private MjData exactly where a cold call leaves them; (d) mutating a returned array never changes the next hit; (e) the LRU is bounded.
One world (about 1 GB): run through dibs."""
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

P = np.array([0.0, 0.0, 0.07])


@pytest.fixture(autouse=True)
def _memo_on(monkeypatch):
    monkeypatch.setenv("IK_SOLVE_CACHE", "1")              # the memo is opt-in


@pytest.fixture(scope="module")
def kin():
    w, _mo, _pl, _b = build(Case(seed=5, arm="extended", square=0.040))
    k = w.kins[0]
    k.p0 = np.array([k.pan_xy[0], k.pan_xy[1] + 0.20, 0.07])         # a target in front of the base
    return k


def _state(k):
    return dict(qpos=k.d.qpos.copy(), xpos=k.d.xpos.copy(), xmat=k.d.xmat.copy(), site=k.d.site_xpos.copy(), n_res=k.n_res)


def _same(a, b):
    return all((a[x].tobytes() == b[x].tobytes()) if isinstance(a[x], np.ndarray) else a[x] == b[x] for x in a)


SEED = np.array([0.0, 0.2, 0.6, 1.0, 0.0])


def _solve(k, **kw):
    return k.solve(k.p0, 0.3, 5.0, SEED, iters=60, **kw)


def test_a_hit_is_bit_identical_to_a_cold_call_including_side_effects(kin, monkeypatch):
    kin._solve_cache.clear()
    monkeypatch.setenv("IK_SOLVE_CACHE", "0")
    n0 = kin.n_res
    cold = _solve(kin)
    s_cold = _state(kin)
    s_cold["n_res"] -= n0
    monkeypatch.setenv("IK_SOLVE_CACHE", "1")
    first = _solve(kin)                                   # a miss: fills the memo
    kin.d.qpos[kin.qa[:5]] = 0.5                          # scramble the state a hit must restore
    mujoco.mj_kinematics(kin.m, kin.d)
    n1 = kin.n_res
    hit = _solve(kin)
    s_hit = _state(kin)
    s_hit["n_res"] -= n1
    for a, b in ((cold, first), (cold, hit)):
        assert a[0].tobytes() == b[0].tobytes() and a[1:] == b[1:]
    assert _same(s_cold, s_hit), "a hit left the counters / MjData different from a cold call"
    assert len(kin._solve_cache) == 1


def test_a_returned_array_is_never_shared_with_the_memo(kin):
    kin._solve_cache.clear()
    q1 = _solve(kin)[0]
    ref = q1.copy()
    q1[:] = 99.0
    q2 = _solve(kin)[0]
    assert q2.tobytes() == ref.tobytes()
    q2[:] = -99.0
    assert _solve(kin)[0].tobytes() == ref.tobytes()


def test_a_moved_base_or_carriage_misses(kin):
    kin._solve_cache.clear()
    base = _solve(kin)
    old = kin.pan_xy.copy()
    try:
        kin.pan_xy = old + np.array([0.0, 0.01])           # the pan axis moved (rail carriage): same arguments, different residual
        moved = _solve(kin)
    finally:
        kin.pan_xy = old
    assert len(kin._solve_cache) == 2
    assert moved is not base                                # (the pan axis only enters through the tilt sign direction: the answer may coincide, the key must still differ: len == 2 above)
    if kin.rail is not None:                               # a rail layout: the carriage qpos is part of the key too
        x0 = kin.rail_x
        kin.set_rail(x0 + 0.05)
        try:
            assert len(kin._solve_cache) == 2
            _solve(kin)
            assert len(kin._solve_cache) == 3
        finally:
            kin.set_rail(x0)


def test_a_model_edit_misses(kin):
    kin._solve_cache.clear()
    base = _solve(kin)
    b = kin.m.jnt_bodyid[int(np.where(kin.m.jnt_qposadr == kin.qa[1])[0][0])]     # the body that carries the lift joint
    old = kin.m.body_pos[b].copy()
    try:
        kin.m.body_pos[b] = old + np.array([0.0, 0.0, 0.003])         # a calibration offset / sag edit of the chain
        edited = _solve(kin)
        assert len(kin._solve_cache) == 2
    finally:
        kin.m.body_pos[b] = old
    assert edited[0].tobytes() != base[0].tobytes() or edited[1:] != base[1:]
    again = _solve(kin)
    assert again[0].tobytes() == base[0].tobytes() and again[1:] == base[1:]
    assert len(kin._solve_cache) == 2


def test_the_memo_is_bounded(kin, monkeypatch):
    kin._solve_cache.clear()
    monkeypatch.setattr(type(kin), "SOLVE_CACHE_MAX", 3)
    for i in range(6):
        kin.solve(kin.p0 + np.array([0.001 * i, 0.0, 0.0]), 0.3, 5.0, SEED, iters=5)
    assert len(kin._solve_cache) == 3
