"""Wrist-camera hardware in the sim (src/robot/wrist_hw.py): flag OFF = Jack's measured housing (the default); ON replaces it with the official hex-nut mount + camera module (visual, collision, mass)
on EVERY gripper (both robots, stock and long arm, slim tips), the `wrist` camera sits at the module's lens face, the planner's Clearance and the touch metric include the
housing, and the folded poses do not jam it into another link. Run from ik_chess/: python -m pytest tests/test_wrist_hw.py -q"""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import scene, wristcam  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402

HW = wristcam.wrist_hw


def _build(monkeypatch, hw, arm, slim=False, **env):
    monkeypatch.setenv("IK_WRIST_HW", "1" if hw else "0")
    monkeypatch.setenv("IK_SLIM_TIPS", "1" if slim else "0")
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    L = layout_for(0.057, arm, two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    m, meta = scene.build(L, arm=arm, with_pieces=False)
    return m, meta


def _hw_geoms(m):
    return [i for i in range(m.ngeom) if "wristhw" in (m.geom(i).name or "")]


def test_flag_off_adds_nothing(monkeypatch):
    m0, _ = _build(monkeypatch, False, "short")
    m1, _ = _build(monkeypatch, True, "short")
    # the official mount REPLACES Jack's measured housing (box + bracket capsule + mass body per robot) instead of stacking on it
    assert not _hw_geoms(m0) and m1.ngeom == m0.ngeom + 22 - 8 and m1.nbody == m0.nbody + 4 - 2     # +11 geoms +2 mass bodies per robot, -2 envelope geoms -2 plate/lens contact geoms -1 mass body per robot
    # off: the wrist camera is Jack's hand-eye pose (the default); on: the official lens face
    assert np.allclose(m0.cam_pos[m0.camera("r0_wrist").id], wristcam.mount_pose("handeye")[:3, 3], atol=1e-6)


@pytest.mark.parametrize("arm,slim", [("short", False), ("long", False), ("long", True)])
def test_both_robots_have_the_hardware(monkeypatch, arm, slim):
    m, meta = _build(monkeypatch, True, arm, slim)
    for k in (0, 1):
        names = {m.geom(i).name for i in _hw_geoms(m) if m.geom(i).name.startswith(f"r{k}_")}
        assert len(names) == 11 and f"r{k}_wristhw_cam_col" in names
        g = m.geom(f"r{k}_wristhw_cam_col")
        assert g.contype[0] > 0 and m.body(g.bodyid[0]).name == f"r{k}_gripper"
        assert g.friction[0] != 2.2                    # not given the jaws' foam friction
    mass_added = m.body("r0_wristhw_mount_mass").mass[0] + m.body("r0_wristhw_cam_mass").mass[0]
    assert abs(mass_added - 0.029) < 1e-6


def test_camera_pose_matches_lens_face(monkeypatch):
    m, meta = _build(monkeypatch, True, "short")
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    Rc, tc = HW.camera_in_gripper()
    gb = m.body("r0_gripper").id
    Rg = d.xmat[gb].reshape(3, 3)
    lens = d.xpos[gb] + Rg @ (tc + Rc @ [0, 0, HW.LENS_FRONT_Z])
    cid = m.camera("r0_wrist").id
    assert np.linalg.norm(d.cam_xpos[cid] - lens) < 1e-3
    axis = -d.cam_xmat[cid].reshape(3, 3)[:, 2]            # MuJoCo cameras look along -z
    mod_z = Rg @ Rc @ [0, 0, 1]
    assert np.degrees(np.arccos(np.clip(axis @ mod_z, -1, 1))) < 0.5


def test_kripner_pose_still_selectable(monkeypatch):
    m, _ = _build(monkeypatch, True, "short", IK_WRIST_MOUNT="kripner_fit")
    assert np.allclose(m.cam_pos[m.camera("r0_wrist").id], wristcam.W.mount_pose("kripner_fit")[:3, 3], atol=1e-6)


def test_wrist_image_aspect_and_fov(monkeypatch):
    """The real stream is 1280x720 (16:9) MJPG, rectified HFOV 74.9 deg (calib/camera_intrinsics_wrist.json); the sim renders the same aspect and FOV (640x360)."""
    m, _ = _build(monkeypatch, True, "short")
    fovy = float(m.cam_fovy[m.camera("r0_wrist").id])
    hfov = 2 * np.degrees(np.arctan(np.tan(np.radians(fovy) / 2) * 640 / 360))
    assert abs(hfov - 74.9) < 1e-6 and abs(wristcam.W.CAM_HFOV - 74.9) < 1e-9


def test_planner_collision_model_includes_housing(monkeypatch):
    from ik_chess.motion import Clearance
    from ik_chess.world import SimWorld
    monkeypatch.setenv("IK_WRIST_HW", "1")
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=1, arm="long")
    w.reset_arms()
    cl = Clearance(w, 0)
    hw = {int(i) for i in _hw_geoms(w.m) if w.m.geom(i).name.startswith("r0_") and w.m.geom_contype[i] > 0}
    assert len(hw) == 9 and hw <= {int(g) for g in cl.arm_g}
    # a piece overlapping the housing shows up as a contact between a housing geom and the piece (this is what the touch hook counts)
    d = w.d
    gb = w.m.body("r0_gripper").id
    Rc, tc = HW.camera_in_gripper()
    centre = d.xpos[gb] + d.xmat[gb].reshape(3, 3) @ (tc + Rc @ [0, 0, 0.01])
    pn = next(n for n in w.names if n.startswith("w_P"))
    w.put(pn, centre[:2], 0.0)
    d.qpos[w.qadr[pn] + 2] = centre[2] - 0.02
    mujoco.mj_forward(w.m, d)
    pg = set(int(g) for g in cl.piece_g[pn])
    hit = [i for i in range(d.ncon) if {int(d.contact[i].geom1), int(d.contact[i].geom2)} & hw and {int(d.contact[i].geom1), int(d.contact[i].geom2)} & pg]
    assert hit


def test_folded_poses_do_not_jam_the_housing(monkeypatch):
    from ik_chess.arm import HOME_Q
    m, meta = _build(monkeypatch, True, "long")
    d = mujoco.MjData(m)
    hw = {i for i in _hw_geoms(m) if m.geom_contype[i] > 0}
    for k in (0, 1):
        rb = meta["robots"][k]
        for a, q in zip(rb["qadr"], HOME_Q):
            d.qpos[a] = q
    mujoco.mj_forward(m, d)
    bad = [(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in d.contact[:d.ncon] if (c.geom1 in hw) != (c.geom2 in hw) and c.dist < 0]
    assert not bad, bad
