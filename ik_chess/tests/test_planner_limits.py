"""Every planner output lies inside the joint limits the executor guard enforces (the arm's own range: the long arm's shoulder_lift is clipped at the spring post, -0.995 rad).
The via-poses of the arcs (`Skills._mids`, used by travel/leave_home/go_home) had hard-coded lifts of -1.0 and -1.3 rad: 0.3 rad outside the long arm's range, so the executor refused the path
(g016 Nd7 4 mm offset: "waypoint 30 of 67 is 0.31 rad outside on joint 1"). Run for the stock (extended) and the long arm.
Run from ik_chess/: python -m pytest tests/test_planner_limits.py -q"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

TOL = 1e-6


def _skills(arm):
    sq = 0.057 if arm == "long" else 0.040
    L = layout_for(sq, arm, two_robots=True, border=0.025)
    w = SimWorld(L, seed=3, arm=arm)
    w.reset_arms()
    return w, Skills(w, 0, log=lambda *a: None)


@pytest.mark.parametrize("arm", ["extended", "long"])
def test_via_poses_inside_the_executor_limits(arm):
    w, mo = _skills(arm)
    lo, hi = mo.srv._joint_limits()
    rng = np.random.default_rng(0)
    for _ in range(20):
        a = np.concatenate([rng.uniform(lo, hi), [0.3]])
        b = np.concatenate([rng.uniform(lo, hi), [0.3]])
        for mids in mo._mids(a, b):
            for q in mids:
                assert (q[:5] >= lo - TOL).all() and (q[:5] <= hi + TOL).all(), f"{arm}: via-pose {np.round(q[:5], 3)} outside {np.round(lo, 3)}..{np.round(hi, 3)}"


@pytest.mark.parametrize("arm", ["extended", "long"])
def test_ik_solutions_and_paths_inside_the_executor_limits(arm):
    w, mo = _skills(arm)
    lo, hi = mo.srv._joint_limits()
    q0 = mo.ready_pose()[:5]
    n = 0
    for xy in ((0.10, 0.15), (0.0, 0.2), (-0.1, 0.18), (0.12, 0.25)):
        for z in (0.03, 0.09, 0.16):
            q, pe, te, he = mo.kin.solve(np.array([xy[0], xy[1], z]), 0.3, 0.0, q0)
            assert (q >= lo - TOL).all() and (q <= hi + TOL).all(), f"{arm}: IK solution {np.round(q, 3)} outside the range"
            n += 1
    path = mo._joint_path(np.append(q0, 0.3), np.append(np.clip(q0 + 0.4, lo, hi), 0.3))
    P = np.array(path)
    assert (P[:, :5] >= lo - TOL).all() and (P[:, :5] <= hi + TOL).all()
    assert n == 12


def test_one_friction_setting_drives_the_sim_jaws_and_the_slip_limit(monkeypatch):
    """IK_JAW_MU is read through scene.jaw_mu() by the scene's jaw geoms AND by the time law's pad limits (timelaw.HeldPiece)."""
    import mujoco
    from ik_chess import scene
    from ik_chess.timelaw import HeldPiece
    res = {}
    for mu in (0.3, 0.8):
        monkeypatch.setenv("IK_JAW_MU", str(mu))
        w = SimWorld(layout_for(0.057, "long", two_robots=True, border=0.025), seed=3, arm="long")
        jaw = [w.m.geom_friction[g][0] for g in range(w.m.ngeom) if "moving_jaw" in w.m.body(w.m.geom_bodyid[g]).name and w.m.geom_contype[g]]
        hp = HeldPiece(mass=0.03, cog_local=np.zeros(3), r_base=0.011, h_cog=0.02)
        res[mu] = (set(np.round(jaw, 6)), hp.c_pivot, hp.a_shear)
        assert scene.jaw_mu() == mu and hp.mu == mu
        assert res[mu][0] == {mu}, res[mu][0]
    assert res[0.8][1] / res[0.3][1] == pytest.approx(0.8 / 0.3) and res[0.8][2] / res[0.3][2] == pytest.approx(0.8 / 0.3)


@pytest.mark.parametrize("arm", ["extended", "long"])
def test_streamed_command_never_leaves_the_joint_range(arm):
    """#258 (scorecard): the executor refuses a path that leaves the range by more than 0.01 rad but let one through that leaves it by up to 0.01 rad, so the stream held q_cmd up to 0.43 deg beyond the
    model's range (stock team27 wrist roll, long b45 pan). Every tick of the stream sent to the servos must be inside the range, for a path whose waypoints overshoot it by 0.006 rad (pan and wrist roll)."""
    w, mo = _skills(arm)
    lo, hi = mo.srv._joint_limits()
    for joint in (0, 4):
        q0 = mo.srv.q_cmd.copy()
        q0[joint] = hi[joint] - 0.3                     # start near the edge (a teleport) so the path is short and tracks
        mo.srv.set_pose(q0)
        mid, end = q0.copy(), q0.copy()
        mid[joint] = hi[joint] - 0.1
        end[joint] = hi[joint] + 0.006
        seen = []
        hook = lambda s: seen.append(np.array(s.q_cmd[:5]))
        mo.srv.hooks.append(hook)
        try:
            mo.srv.run_mj([mid, end])
        finally:
            mo.srv.hooks.remove(hook)
        Q = np.array(seen)
        assert len(Q) > 20
        excess = np.maximum(lo - Q, Q - hi).max()
        assert excess <= 1e-9, f"{arm} joint {joint}: command left the range by {np.degrees(excess):.3f} deg"
        assert Q[:, joint].max() > hi[joint] - 0.01, "the path must actually reach the range edge"
