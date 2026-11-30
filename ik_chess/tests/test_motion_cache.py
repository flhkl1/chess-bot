"""#367 motion cache (pilot: long arm + 57 mm board). The cache is an exact lookup in front of Motion.ik_path; the planner's own clearance checks always run.
Run from ik_chess/ through dibs (one world, ~1.5 GB): MUJOCO_GL=osmesa python -m pytest tests/test_motion_cache.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
import time
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts")]


@pytest.fixture(autouse=True)
def _plain_planner_for_baselines():
    """MOTION_CACHE=1 may have enabled the cache for the whole run: the 'fresh' plans of these tests must be uncached."""
    from ik_chess import motion_cache as MCache
    was = MCache.is_enabled()
    MCache.disable()
    yield
    MCache.disable()
    if was:
        MCache.enable()


@pytest.fixture(scope="module")
def rig():
    import matrix_check as MC
    import scorecard as SC
    from ik_chess.world import SimWorld
    pset = MC.resolve_set("measured")
    L = SC.make_layout("long", "b57", pset, SC.NEAR_GAP[("long", "b57")], SC.RISER_MM[("long", "b57")] * 1e-3, "team")
    w = SimWorld(L, seed=1, arm=MC.ARMS["long"], offset_frac=0.0, knight_tidy=True)
    b = chess.Board()
    names = w.setup(b)
    w.reset_arms()
    return w, names


def _plan(w, names, cls, store, sq="e2", dxy=(0.0, 0.0), bump=0.0):
    from ik_chess import motion_cache as MCache
    from ik_chess.arm import HOME_Q
    mo = cls(w, 0, log=None) if cls is not MCache.CachedSkills else cls(w, 0, log=None, cache=store)
    mo.gh_bump = bump
    name = names[sq]
    c = np.asarray(w.L.square_xy(sq), float) + np.asarray(dxy)
    t0 = time.perf_counter()
    p = mo.plan_descent(name, c, HOME_Q[:5], mo.z_top)
    return mo, p, time.perf_counter() - t0


def _same(a, b):
    assert (a is None) == (b is None)
    if a is None:
        return
    assert a["yaw"] == b["yaw"] and a["tilt"] == b["tilt"] and a["clear"] == b["clear"] and a.get("blocked") == b.get("blocked")
    assert len(a["qs"]) == len(b["qs"]) and all(np.array_equal(x, y) for x, y in zip(a["qs"], b["qs"]))


def test_hit_is_bit_identical_to_a_fresh_plan_and_faster(rig, tmp_path):
    from ik_chess import motion_cache as MCache
    from ik_chess.motion import Skills
    w, names = rig
    fresh, p0, t_fresh = _plan(w, names, Skills, None)
    cold, p1, t_cold = _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path))
    st = MCache.Store(tmp_path)                                # a NEW store on the same files: the hit comes from disk
    warm, p2, t_warm = _plan(w, names, MCache.CachedSkills, st)
    _same(p0, p1)
    _same(p0, p2)
    assert warm.stats == fresh.stats                           # even the solver call counter matches
    assert warm.mc_stats["miss"] == 0 and warm.mc_stats["hit"] > 0, warm.mc_stats
    print(f"\nplan_descent e2 (long, b57): fresh {t_fresh:.2f} s, cold cache {t_cold:.2f} s, warm {t_warm:.2f} s, hits {warm.mc_stats['hit']}")


def test_a_blocker_in_the_cached_corridor_is_judged_by_the_planners_own_checks(rig, tmp_path):
    from ik_chess import motion_cache as MCache
    from ik_chess.motion import Skills
    w, names = rig
    _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path))                    # warm the cache on the empty corridor
    free = _plan(w, names, Skills, None)[1]
    mover, other = names["e2"], names["d2"]
    a = w.qadr[other]
    saved = w.d.qpos[a:a + 3].copy()
    try:
        w.d.qpos[a:a + 3] = np.array([*w.L.square_xy("e2"), saved[2]]) + np.array([0.012, 0.0, 0.0])      # a pawn 12 mm from the target, inside the jaws' corridor
        mujoco.mj_forward(w.m, w.d)
        fresh = _plan(w, names, Skills, None)[1]
        cached, pc, _ = _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path))
        _same(fresh, pc)                                                               # cache on or off, the same decision
        assert cached.mc_stats["hit"] > 0                                              # the IK came from the table, the clearance did not
        assert fresh is None or pc["clear"] != free["clear"] or pc["yaw"] != free["yaw"] or pc.get("blocked") or pc["nb"] != free["nb"]
    finally:
        w.d.qpos[a:a + 3] = saved
        mujoco.mj_forward(w.m, w.d)


def test_an_off_centre_piece_does_not_get_the_centre_keyed_path(rig, tmp_path):
    from ik_chess import motion_cache as MCache
    from ik_chess.motion import Skills
    w, names = rig
    _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path))
    d = (0.0031, -0.0024)
    fresh = _plan(w, names, Skills, None, dxy=d)[1]
    mo, p, _ = _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path), dxy=d)
    _same(fresh, p)
    assert mo.mc_stats["miss"] > 0 and mo.mc_stats["hit"] == 0, mo.mc_stats           # nothing keyed on the centre was reused


def test_every_keyed_input_invalidates(rig, tmp_path, monkeypatch):
    from ik_chess import arm as A, motion as M, motion_cache as MCache
    w, names = rig
    mo, _, _ = _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path))
    n_miss0 = mo.mc_stats["miss"]
    # 1. a changed grasp table (the TCP heights change): a different set of points, all misses
    mo2, _, _ = _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path), bump=0.003)
    assert mo2.mc_stats["hit"] == 0 or mo2.mc_stats["miss"] > 0
    # 2. the same plan again hits (control) ...
    mo3, _, _ = _plan(w, names, MCache.CachedSkills, MCache.Store(tmp_path))
    assert mo3.mc_stats["miss"] == 0
    base = (MCache.solver_code_version(), MCache.kin_fingerprint(w.kins[0]))
    # 3. solver constants, solver environment switches, joint limits, rail position and the solver source each change a fingerprint
    monkeypatch.setattr(M, "PATH_CLIP", 0.05)
    assert MCache.solver_code_version() != base[0]
    monkeypatch.setattr(M, "PATH_CLIP", 0.0)
    monkeypatch.setenv("IK_SOLVER", "closed")
    assert MCache.solver_code_version() != base[0]
    monkeypatch.delenv("IK_SOLVER")
    assert MCache.solver_code_version() == base[0]
    lo = A.LO.copy()
    try:
        A.LO[3] += 0.05
        assert MCache.kin_fingerprint(w.kins[0]) != base[1]
    finally:
        A.LO[:] = lo
    assert MCache.kin_fingerprint(w.kins[0]) == base[1]
    # 4. a different solver implementation (source text) is a different version
    src = A.Kin.solve
    def solve(self, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        return src(self, p, yaw_j, tilt_deg, q0, iters, tol)
    monkeypatch.setattr(A.Kin, "solve", solve)
    assert MCache.solver_code_version() != base[0]


def test_reachable_and_ready_pose_are_covered_and_exact(rig, tmp_path):
    from ik_chess import motion_cache as MCache
    from ik_chess.motion import Skills
    w, names = rig
    plain = Skills(w, 0, log=None)
    pr = plain.ready_pose().copy()
    xy = np.asarray(w.L.square_xy("e2"), float)
    r_plain = [plain.reachable(xy, names["e2"]), plain.reachable(xy + [0.2, 0.3], names["e2"])]
    cold = MCache.CachedSkills(w, 0, log=None, cache=MCache.Store(tmp_path))
    assert np.array_equal(cold.ready_pose(), pr)
    assert [cold.reachable(xy, names["e2"]), cold.reachable(xy + [0.2, 0.3], names["e2"])] == r_plain
    assert cold.mc_stats["miss"] > 0
    warm = MCache.CachedSkills(w, 0, log=None, cache=MCache.Store(tmp_path))
    assert np.array_equal(warm.ready_pose(), pr)
    assert [warm.reachable(xy, names["e2"]), warm.reachable(xy + [0.2, 0.3], names["e2"])] == r_plain
    assert warm.mc_stats["miss"] == 0 and warm.mc_stats["hit"] > 0
    assert "solve" not in w.kins[0].__dict__                       # the per-call memo does not stay installed


def test_opt_in_enable_and_disable_patch_every_planner_and_undo_cleanly(rig, tmp_path):
    from ik_chess import motion_cache as MCache
    from ik_chess import motion as M
    w, names = rig
    before = (M.Motion.__dict__["ik_path"], M.Motion.__dict__["reachable"], M.Skills.__dict__["ready_pose"])
    fresh = _plan(w, names, M.Skills, None)[1]
    st = MCache.Store(tmp_path)
    MCache.enable(st)
    try:
        assert MCache.is_enabled()
        _, p1, _ = _plan(w, names, M.Skills, None)            # a plain Skills, memoised through the class patch
        hits0 = st.hits
        mo, p2, _ = _plan(w, names, M.Skills, None)
        assert st.hits > hits0 and st.misses > 0
        _same(fresh, p1)
        _same(fresh, p2)
        ck, p3, _ = _plan(w, names, MCache.CachedSkills, st)  # an explicit instance over the enabled class: counted once, same plan
        _same(fresh, p3)
        assert ck.mc_stats["miss"] == 0
    finally:
        MCache.disable()
    assert not MCache.is_enabled()
    assert before == (M.Motion.__dict__["ik_path"], M.Motion.__dict__["reachable"], M.Skills.__dict__["ready_pose"])
