"""Jack's REAL wrist camera is in every IK sim by default (issue: wrist-in-sim; user 2026-11-23: "make sure the wrist camera and its mount is included in IK simulations").

A default-built world (no flags, no layout overrides) of every arm variant carries the measured housing + bracket (calib/ik_real.json setup.wrist_housing placed by calib/wrist_hand_eye.json,
real/wrist_housing.py), the 35 g point mass at the camera centre, and renders the `wrist` camera at the hand-eye pose. The planner's clearance model (the same layout.wrist_geoms the real twin
builds from the same files) must equal the scene geometry. The official hex-nut mount (IK_WRIST_HW=1) stays an explicit comparison opt-in and REPLACES the measured housing, never stacks on it.
Run from ik_chess/: python -m pytest tests/test_wrist_default.py -q"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import scene  # noqa: E402
from ik_chess.geometry import Layout, layout_for  # noqa: E402
from real.wrist_housing import housing_geoms, housing_mass  # noqa: E402

CALIB = Path(__file__).resolve().parents[2] / "calib"
HE = CALIB / "wrist_hand_eye.json"
SPEC = json.loads((CALIB / "ik_real.json").read_text())["setup"]["wrist_housing"]
ARMS = ["short", "extended", "long"]       # short = the stock SO-101


@pytest.fixture(autouse=True)
def _no_flags(monkeypatch):
    for k in ("IK_WRIST_HW", "IK_WRIST_MOUNT"):
        monkeypatch.delenv(k, raising=False)


def _build(arm, **kw):
    L = layout_for(0.057, arm, two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    return scene.build(L, arm=arm, with_pieces=False, **kw)[0]


def _mount_geoms(m, k=0):
    return [i for i in range(m.ngeom) if (m.geom(i).name or "").startswith(f"r{k}_wristmount_") and m.geom(i).type[0] != mujoco.mjtGeom.mjGEOM_SPHERE]


@pytest.mark.parametrize("arm", ARMS)
def test_default_world_has_the_real_housing_bracket_and_mass(arm):
    m = _build(arm)
    want = housing_geoms(HE, SPEC)
    for k in (0, 1):
        gs = _mount_geoms(m, k)
        kinds = sorted(int(m.geom_type[i]) for i in gs)
        assert kinds == sorted([int(mujoco.mjtGeom.mjGEOM_BOX)] + [int(mujoco.mjtGeom.mjGEOM_CAPSULE)] * (len(want) - 1)), f"robot {k}: housing box + bracket capsules missing ({len(gs)} geoms)"
        assert all(m.body(m.geom_bodyid[i]).name == f"r{k}_gripper" for i in gs)
        b = m.body(f"r{k}_wristmount_mass")                                   # raises if absent
        assert abs(b.mass[0] - 0.035) < 1e-9
        assert np.allclose(b.pos, housing_mass(HE, SPEC)[1], atol=1e-6)


@pytest.mark.parametrize("arm", ARMS)
def test_scene_geometry_equals_the_planners_wrist_housing_within_half_a_mm(arm):
    m = _build(arm)
    want = housing_geoms(HE, SPEC)           # what the real twin hands the planner (twin.py) from the same files
    gs = _mount_geoms(m, 0)
    boxes = [i for i in gs if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX]
    caps = [i for i in gs if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_CAPSULE]
    wb = [g for g in want if g[0] == "box"]
    wc = [g for g in want if g[0] == "capsule"]
    assert len(boxes) == len(wb) and len(caps) == len(wc)
    for i, g in zip(boxes, wb):
        assert np.abs(m.geom_pos[i] - g[1]).max() < 5e-4 and np.abs(m.geom_size[i] - g[3]).max() < 5e-4
        assert np.abs(m.geom_quat[i] - np.array(g[2])).max() < 1e-4
    for i, g in zip(caps, wc):
        # MuJoCo stores a fromto capsule as centre + half length + orientation: compare the end points
        c, hl, R = m.geom_pos[i], m.geom_size[i][1], m.geom_quat[i]
        M = np.zeros(9)
        mujoco.mju_quat2Mat(M, R)
        ax = M.reshape(3, 3)[:, 2]
        ends = sorted([tuple(c - hl * ax), tuple(c + hl * ax)])
        assert np.abs(np.array(ends) - np.array(sorted([g[1][:3], g[1][3:]]))).max() < 5e-4
        assert abs(m.geom_size[i][0] - g[2]) < 5e-4


def test_default_layout_carries_the_housing_and_mass():
    L = Layout()
    assert L.wrist_geoms == housing_geoms(HE, SPEC) and L.wrist_mass == housing_mass(HE, SPEC)
    assert layout_for(0.057, "long").wrist_geoms == L.wrist_geoms
    assert Layout(wrist_geoms=(), wrist_mass=()).wrist_geoms == ()            # an explicit opt-out still exists (A/B comparisons)


@pytest.mark.parametrize("arm", ARMS)
def test_render_camera_equals_the_hand_eye_calibration(arm):
    m = _build(arm)
    T = np.array(json.loads(HE.read_text())["T_gripper_cam"], float)
    cid = m.camera("r0_wrist").id
    assert np.abs(m.cam_pos[cid] - T[:3, 3]).max() < 1e-6
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, m.cam_quat[cid])
    assert np.abs(R.reshape(3, 3) - T[:3, :3] * np.array([1, -1, -1])).max() < 1e-6          # MuJoCo camera axes = OpenCV with y, z flipped
    assert m.cam_bodyid[cid] == m.body("r0_gripper").id


def test_official_hex_nut_mount_is_an_opt_in_that_replaces_the_measured_housing(monkeypatch):
    monkeypatch.setenv("IK_WRIST_HW", "1")
    m = _build("short")
    assert not _mount_geoms(m, 0) and not any((m.body(i).name or "").endswith("wristmount_mass") for i in range(m.nbody))
    assert any("wristhw" in (m.geom(i).name or "") for i in range(m.ngeom))
