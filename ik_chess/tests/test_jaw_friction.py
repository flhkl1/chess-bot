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
    jaw = [g for g in range(m.ngeom) if coll(g) and B(m.geom_bodyid[g]).endswith(("moving_jaw_so101_v1", "gripper"))]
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
