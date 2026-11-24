"""The friction MuJoCo APPLIES on jaw-pad / piece contacts equals the jaw friction setting (IK_JAW_MU), for every piece type and both robots.
MuJoCo combines two geoms' friction with max() unless one geom has the higher `priority`: the jaws have priority 1 and the pieces 0 (friction 0.6), so the jaws' value wins. A test of the jaw
geom's own friction alone would still pass if someone gave the pieces priority 1 (then max(0.3, 0.6) = 0.6 would apply silently); this reads the contact friction MuJoCo really uses.
Run from ik_chess/: python -m pytest tests/test_jaw_friction.py -q"""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import scene  # noqa: E402


def _expected_mu(mu_env):
    jm = getattr(scene, "jaw_mu", None)          # the single accessor (once it exists); the env value until then
    return float(jm()) if callable(jm) else float(mu_env)


@pytest.mark.parametrize("mu", ["0.3", "0.8"])
def test_applied_jaw_piece_friction_equals_the_jaw_setting(monkeypatch, mu):
    monkeypatch.setenv("IK_JAW_MU", mu)
    m, meta = scene.build(arm="long")
    d = mujoco.MjData(m)
    B = lambda b: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
    coll = lambda g: bool(m.geom_contype[g] or m.geom_conaffinity[g])
    # the PAD/JAW collision geoms only: the wrist housing (IK_WRIST_HW=1: hex-nut mount, camera) is added after the friction loop to the same bodies and keeps default friction/priority
    jaw = [g for g in range(m.ngeom) if coll(g) and B(m.geom_bodyid[g]).endswith(("moving_jaw_so101_v1", "gripper"))
           and "wristhw" not in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")]
    assert jaw, "no jaw collision geoms found"
    pieces = list(meta["piece_start"].keys())
    want = _expected_mu(mu)
    picks = [next(p for p in pieces if p.startswith(k)) for k in ("w_P", "w_K", "b_P", "b_K")]       # a pawn and a king per colour (both arms' jaws are exercised below)
    seen = {}
    for pn in picks:
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, pn)
        qa = m.jnt_qposadr[m.body_jntadr[bid]]
        n_contacts = 0
        for g in jaw:
            mujoco.mj_resetData(m, d)
            mujoco.mj_forward(m, d)
            d.qpos[qa:qa + 3] = d.geom_xpos[g] - np.array([0, 0, 0.02])           # overlap the piece with this jaw geom
            mujoco.mj_forward(m, d)
            for i in range(d.ncon):
                c = d.contact[i]
                if g in (c.geom1, c.geom2):
                    other = c.geom2 if c.geom1 == g else c.geom1
                    if m.geom_bodyid[other] == bid:
                        n_contacts += 1
                        assert abs(float(c.friction[0]) - want) < 1e-6, f"{pn} vs jaw geom {g}: MuJoCo applies sliding friction {float(c.friction[0])}, jaw setting {want}"
                        break
        seen[pn] = n_contacts
        assert n_contacts >= 1, f"no jaw contact produced for {pn}"
    assert all(v >= 1 for v in seen.values()), seen


# housing=False now runs with Jack's real wrist camera (the sim default since #234): same e7e5 "b_P_4 stuck in the gripper" as test_floor_clearance (#259). Strict xfail until that is fixed.
# housing=True (official hex-nut mount) fails the same way on main without the camera (dibs 5322 baseline), not caused by #234.
@pytest.mark.parametrize("housing", [pytest.param(False, marks=pytest.mark.xfail(strict=True, reason="#259: the camera box steers e7e5 to a heading where a pawn sticks at release")), True])
def test_housing_geoms_never_contact_pieces_in_a_ply(monkeypatch, housing):
    """With the wrist housing on, its geoms (named wristhw*) keep the default friction 1.0 (priority 0), so an accidental housing-to-piece contact would grip harder than the pads.
    A normal ply must never produce one. (Left as is: no deliberate low friction on the housing geoms; that is the wristcam agent's model.)"""
    import chess
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.vision import Refiner
    from ik_chess.world import SimWorld
    if housing:
        if not any("IK_WRIST_HW" in p.read_text() for p in (Path(__file__).resolve().parents[1] / "ik_chess").glob("*.py")):
            pytest.skip("the wrist housing (IK_WRIST_HW) is not in this tree")
        monkeypatch.setenv("IK_WRIST_HW", "1")
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.05, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=3))
    pl.adjust = False
    b = chess.Board()
    pl.reset(b)
    m = w.m
    hw = {g for g in range(m.ngeom) if "wristhw" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")}
    if housing:
        assert hw, "the housing geoms (wristhw*) were not found with IK_WRIST_HW=1"
    piece_g = {int(g) for gs in mos[0].cl.piece_g.values() for g in gs}
    hits = [0]

    def hook(srv):
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in hw and g2 in piece_g) or (g2 in hw and g1 in piece_g):
                hits[0] += 1
    w.clock.hooks.append(hook)
    for uci in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(uci)
        r = pl.play(b, mv)
        assert r.ok, (uci, r.phase, r.why)
        b.push(mv)
    assert hits[0] == 0, f"{hits[0]} housing-to-piece contact ticks in a normal ply"
