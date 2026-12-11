"""The real wrist camera (thin plate + lens barrel) takes part in the physics of every sim by default, so a camera hit is visible in the truth world even when the planner's belief was wrong
(noise / tilt runs, #170). The envelope box (real/wrist_housing.housing_geoms) stays planner-only: no contacts. Run from ik_chess/: python -m pytest tests/test_wrist_contacts.py -q"""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import scene, wristrig  # noqa: E402
from ik_chess.geometry import Layout, layout_for  # noqa: E402

ARMS = ["short", "long"]


@pytest.fixture(autouse=True)
def _no_flags(monkeypatch):
    for k in ("IK_WRIST_HW", "IK_WRIST_MOUNT", "IK_HOUSING_PHYSICS", "IK_GHOST_HOUSING", "IK_WRIST_CONTACTS"):
        monkeypatch.delenv(k, raising=False)


def _build(arm, with_pieces=False, **kw):
    L = layout_for(0.057, arm, two_robots=True, border=0.025, piece_set="polyhaven_staunton").with_(**kw)
    return scene.build(L, arm=arm, with_pieces=with_pieces)[0]


def _cam_geoms(m, k=0):
    return [i for i in range(m.ngeom) if (m.geom(i).name or "").startswith(f"r{k}_wristcam_")]


def _mount_geoms(m, k=0):
    return [i for i in range(m.ngeom) if (m.geom(i).name or "").startswith(f"r{k}_wristmount_") and m.geom_type[i] != mujoco.mjtGeom.mjGEOM_SPHERE]


def _R(q):
    M = np.zeros(9)
    mujoco.mju_quat2Mat(M, np.asarray(q, float))
    return M.reshape(3, 3)


@pytest.mark.parametrize("arm", ARMS)
def test_default_world_has_the_plate_and_lens_with_contacts_and_the_envelope_without(arm):
    m = _build(arm)
    for k in (0, 1):
        cams = _cam_geoms(m, k)
        assert sorted(int(m.geom_type[i]) for i in cams) == sorted([int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_CYLINDER)]), f"robot {k}: plate + lens missing"
        assert all(m.geom_contype[i] == 1 and m.geom_conaffinity[i] == 1 for i in cams)
        assert all(m.body(m.geom_bodyid[i]).name == f"r{k}_gripper" for i in cams)
        envelope = _mount_geoms(m, k)
        assert envelope and all(m.geom_contype[i] == 0 and m.geom_conaffinity[i] == 0 for i in envelope), "the envelope must stay planner-only"


def test_plate_and_lens_lie_inside_the_planners_envelope_box():
    """The envelope contains the measured camera; the physics solids are a subset of it (so a contact never happens where the planner thought it was clear by more than its own margin)."""
    env = next(g for g in wristrig.geoms() if g[0] == "box")
    Re, ce, he = _R(env[2]), np.array(env[1]), np.array(env[3])

    def inside(p):
        return bool(np.all(np.abs(Re.T @ (np.asarray(p) - ce)) <= he + 1e-6))

    for g in wristrig.contacts():
        R, c = _R(g[2]), np.array(g[1])
        if g[0] == "box":
            pts = [c + R @ (np.array(s) * np.array(g[3])) for s in np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).reshape(3, -1).T]
        else:
            r, hl = g[3]
            pts = [c + R @ np.array([r * np.cos(a), r * np.sin(a), z]) for a in np.linspace(0, 2 * np.pi, 8, endpoint=False) for z in (-hl, hl)]
        assert all(inside(p) for p in pts), f"{g[0]} sticks out of the envelope box"


@pytest.mark.parametrize("arm", ["short", "long"])
def test_no_contact_between_the_camera_and_its_own_gripper_or_wrist(arm):
    m = _build(arm)
    d = mujoco.MjData(m)
    cams = set(_cam_geoms(m, 0))
    for jaw in (0.0, 0.8, 1.5):
        mujoco.mj_resetData(m, d)
        d.qpos[m.jnt_qposadr[m.joint("r0_gripper").id]] = jaw
        mujoco.mj_forward(m, d)
        own = [(int(c.geom1), int(c.geom2)) for c in d.contact[:d.ncon] if (int(c.geom1) in cams) ^ (int(c.geom2) in cams)]
        assert not own, f"jaw {jaw}: the camera touches {[(m.geom(a).name, m.geom(b).name) for a, b in own]}"


def test_a_piece_pushed_against_the_plate_makes_a_contact():
    """The truth world sees a camera hit: a pawn placed into the plate produces a contact with it."""
    m = _build("long", with_pieces=True)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    plate = next(i for i in _cam_geoms(m, 0) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX)
    pawn = next(b for b in range(m.nbody) if (m.body(b).name or "").startswith("w_P_"))
    qa = m.jnt_qposadr[m.body_jntadr[pawn]]
    d.qpos[qa:qa + 3] = d.geom_xpos[plate] - np.array([0, 0, 0.01])
    mujoco.mj_forward(m, d)
    hits = [c for c in d.contact[:d.ncon] if plate in (int(c.geom1), int(c.geom2)) and pawn in (int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2]))]
    assert hits, "a pawn inside the plate produced no contact"


def test_layout_opt_out_and_official_mount_replace_it(monkeypatch):
    assert not _cam_geoms(_build("short", wrist_contacts=()), 0)
    assert Layout(wrist_contacts=()).wrist_contacts == ()
    monkeypatch.setenv("IK_WRIST_HW", "1")
    m = _build("short")
    assert not _cam_geoms(m, 0) and not _mount_geoms(m, 0), "the official hex-nut mount must replace Jack's camera, not stack on it"


def test_the_env_opt_out_drops_the_plate_and_lens_and_keeps_the_envelope(monkeypatch):
    """IK_WRIST_CONTACTS=0 (set by the real-arm launchers, PR #610): the twin of the Dec 10 games, without the camera solids; the planner's envelope box stays."""
    monkeypatch.setenv("IK_WRIST_CONTACTS", "0")
    m = _build("long")
    assert _cam_geoms(m) == [] and _mount_geoms(m)
    monkeypatch.setenv("IK_WRIST_CONTACTS", "1")
    assert len(_cam_geoms(_build("long"))) == 2

