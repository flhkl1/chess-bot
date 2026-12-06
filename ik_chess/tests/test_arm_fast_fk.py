"""The solver's arm-only forward kinematics (arm._ArmFK) must be bit-identical to the full scene model: every chain body's xpos / xquat / xmat and the TCP site, on 10^5 random joint
configurations (carriage included on a rail world), and a solve() through it must give the same bytes, n_res and MjData as the full-model solve. A model edit after construction is seen.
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


@pytest.fixture(scope="module")
def rig(request):
    os.environ["IK_FAST_FK"] = "1"                         # the chain model is opt-in
    try:
        w, _mo, _pl, _b = build(Case(seed=5, arm="extended", square=0.040))
    finally:
        del os.environ["IK_FAST_FK"]
    from ik_chess.arm import Kin
    k = w.kins[0]
    assert k._fast is not None, "the reduced chain model was not built (or failed its own bitwise validation)"
    os.environ["IK_FAST_FK"] = "0"
    try:
        twin = Kin(w.m, w.meta, 0)                         # same model, full-scene kinematics in the solver
    finally:
        del os.environ["IK_FAST_FK"]
    assert twin._fast is None
    return w, k, twin


def test_chain_bodies_and_site_are_bitwise_the_full_model_on_1e5_configs(rig):
    w, k, _ = rig
    f, rng = k._fast, np.random.default_rng(1)
    d = mujoco.MjData(w.m)
    bad = 0
    for _ in range(100_000):
        d.qpos[f.fq] = rng.uniform(-3.5, 3.5, len(f.fq))
        mujoco.mj_kinematics(w.m, d)
        f.d.qpos[f.rq] = d.qpos[f.fq]
        mujoco.mj_kinematics(f.m, f.d)
        for i, b in enumerate(f.bodies):
            for x in ("xpos", "xquat", "xmat"):
                bad += getattr(d, x)[b].tobytes() != getattr(f.d, x)[i + 1].tobytes()
        bad += d.site_xpos[f.site].tobytes() != f.d.site_xpos[0].tobytes()
        bad += d.site_xmat[f.site].tobytes() != f.d.site_xmat[0].tobytes()
    assert bad == 0


def _state(k):
    return k.d.qpos.tobytes(), k.d.xpos.tobytes(), k.d.xmat.tobytes(), k.d.site_xpos.tobytes(), k.n_res


def test_solve_through_the_chain_model_is_bitwise_the_full_model_solve_with_the_same_side_effects(rig, monkeypatch):
    w, k, twin = rig
    monkeypatch.setenv("IK_SOLVE_CACHE", "0")              # compare the two kinematics paths, not the memo
    rng = np.random.default_rng(2)
    for _ in range(25):
        p = np.array([k.pan_xy[0] + rng.uniform(-0.1, 0.1), k.pan_xy[1] + rng.uniform(0.12, 0.3), rng.uniform(0.03, 0.15)])
        yaw, tilt = rng.uniform(-1, 1), rng.uniform(-10, 20)
        q0 = np.array([0.0, 0.2, 0.6, 1.0, 0.0]) + rng.uniform(-0.2, 0.2, 5)
        n0, n1 = k.n_res, twin.n_res
        a, b = k.solve(p, yaw, tilt, q0, iters=60), twin.solve(p, yaw, tilt, q0, iters=60)
        assert a[0].tobytes() == b[0].tobytes() and a[1:] == b[1:]
        sa, sb = _state(k), _state(twin)
        assert sa[:4] == sb[:4], "the full MjData left behind differs"
        assert sa[4] - n0 == sb[4] - n1


def test_a_model_edit_after_construction_is_seen_by_the_chain_model(rig, monkeypatch):
    w, k, twin = rig
    monkeypatch.setenv("IK_SOLVE_CACHE", "0")
    b = int(w.m.jnt_bodyid[int(np.where(w.m.jnt_qposadr == k.qa[1])[0][0])])
    old = w.m.body_pos[b].copy()
    p = np.array([k.pan_xy[0], k.pan_xy[1] + 0.2, 0.07])
    q0 = np.array([0.0, 0.2, 0.6, 1.0, 0.0])
    try:
        w.m.body_pos[b] = old + np.array([0.0, 0.0, 0.004])
        a, c = k.solve(p, 0.3, 5.0, q0, iters=60), twin.solve(p, 0.3, 5.0, q0, iters=60)
    finally:
        w.m.body_pos[b] = old
    assert a[0].tobytes() == c[0].tobytes() and a[1:] == c[1:]
    assert a[0].tobytes() != k.solve(p, 0.3, 5.0, q0, iters=60)[0].tobytes()      # and the unedited model gives a different answer
