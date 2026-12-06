"""ONE source of truth for the distal (wrist) mass, and every model that has a gripper carries it (elbow agent, PR #296: "the sim leaves out the wrist-camera mount").
Source: hardware/so101_extended_print/masses_pla.json "wrist_camera" (35 g ESTIMATE: camera board + lens + plate/tab + screws + cable stub; the print kit's 12.3 g mount is INSIDE it, never add both).
Asserted here: that number is what the IK sim of every arm variant adds (point mass at the hand-eye camera centre), the distal body masses add up to stock gripper + moving jaw + that camera mass,
the torque model's gravity torques change by exactly the camera's moment about each joint, and src/robot/arms/pla_masses (the structural models' loader) reads the same file.
Run from ik_chess/ (about 2 GB; through dibs): python -m pytest tests/test_distal_mass.py -q"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(ROOT / "src" / "robot" / "arms"))
from ik_chess import scene  # noqa: E402
from ik_chess.arm import TorqueModel  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from real.wrist_housing import housing_geoms, housing_mass  # noqa: E402

J = json.loads((ROOT / "hardware" / "so101_extended_print" / "masses_pla.json").read_text())
CAMERA_KG = float(J["wrist_camera"]["measured_g"] if J["wrist_camera"].get("measured_g") is not None else J["wrist_camera"]["total_g"]) / 1000.0
STOCK = J["sim_stock_body_masses_kg"]
ARMS = ["short", "extended", "long"]
SPEC = json.loads((ROOT / "calib" / "ik_real.json").read_text())["setup"]["wrist_housing"]
HE = ROOT / "calib" / "wrist_hand_eye.json"


@pytest.fixture(autouse=True)
def _env(monkeypatch):
    for k in ("IK_WRIST_HW", "IK_SLIM_TIPS", "IK_PLA_MASSES"):
        monkeypatch.delenv(k, raising=False)


def _build(arm, **kw):
    L = layout_for(0.057 if arm == "long" else 0.04, arm, two_robots=True, border=0.025)
    L = L.with_(wrist_geoms=housing_geoms(HE, SPEC), wrist_mass=housing_mass(HE, SPEC)).with_(**kw)      # the camera as the real twin builds it (the sim default only after #235)
    return scene.build(L, arm=arm, with_pieces=False)


def _distal(m, k=0):
    root = m.body(f"r{k}_gripper").id
    ids = [b for b in range(m.nbody) if b == root or root in _ancestors(m, b)]
    return float(sum(m.body_mass[b] for b in ids)), ids


def _ancestors(m, b):
    out = []
    while b > 0:
        b = int(m.body_parentid[b])
        out.append(b)
    return out


def test_one_number_everywhere():
    assert abs(housing_mass(HE, SPEC)[0] - CAMERA_KG) < 1e-12
    import pla_masses
    assert abs(pla_masses.wrist_camera_mass_kg() - CAMERA_KG) < 1e-12
    assert J["wrist_camera"]["total_g"] >= J["printed_parts"]["wrist_camera_mount"]["net_g"], "the camera total must contain the printed mount, not exclude it"
    assert "wrist_camera_mount" not in pla_masses.load_masses(), "load_masses returns body masses; the camera is a point mass added separately, never twice"


@pytest.mark.parametrize("arm", ARMS)
def test_every_arm_variant_carries_the_camera_mass_at_the_camera(arm):
    m, meta = _build(arm)
    m0, _ = _build(arm, wrist_mass=())
    for k in (0, 1):
        d_with, ids = _distal(m, k)
        d_without, _ = _distal(m0, k)
        assert abs(d_with - d_without - CAMERA_KG) < 1e-9, f"{arm} robot {k}: the camera mass {1000 * (d_with - d_without):.2f} g is not {1000 * CAMERA_KG:.1f} g"
        assert abs(d_without - (STOCK["gripper"] + STOCK["moving_jaw_so101_v1"])) < 1e-6, f"{arm} robot {k}: distal body masses are not the stock gripper + moving jaw"
        b = m.body(f"r{k}_wristmount_mass")
        assert b.mass[0] == pytest.approx(CAMERA_KG) and m.body(int(b.parentid[0])).name == f"r{k}_gripper"
        T = np.array(json.loads((ROOT / "calib" / "wrist_hand_eye.json").read_text())["T_gripper_cam"], float)
        assert np.allclose(b.pos, T[:3, 3], atol=1e-6), "the mass is not at the hand-eye camera centre"


@pytest.mark.parametrize("official", [False, True])
def test_the_added_masses_have_their_centre_of_mass_at_their_body_origin(monkeypatch, official):
    """Regression (found by the torque-moment test): MjSpec left body ipos equal to pos, so the camera mass sat at TWICE its offset from the gripper (135 mm below it instead of 68). Applies to the official mount's mass bodies too."""
    if official:
        monkeypatch.setenv("IK_WRIST_HW", "1")
    m, _ = _build("short")
    names = [m.body(i).name for i in range(m.nbody) if m.body(i).name.endswith(("_mass",))]
    assert names, "no added mass bodies found"
    for n in names:
        assert np.allclose(m.body(n).ipos, 0.0, atol=1e-12), f"{n}: COM offset {m.body(n).ipos} from its body origin"


@pytest.mark.parametrize("arm", ARMS)
def test_the_torque_model_sees_the_camera_moment_on_every_joint(arm):
    """The torque / thermal budget (arm.TorqueModel, built from the world's model) changes by exactly -(r x m g) . axis for the camera on each of the 5 arm joints."""
    m1, meta1 = _build(arm)
    m0, meta0 = _build(arm, wrist_mass=())
    q5 = np.array([0.0, -0.5, 0.9, 0.6, 0.3])
    t1, t0 = TorqueModel(m1, meta1).tau(q5, np.zeros(5), np.zeros(5)), TorqueModel(m0, meta0).tau(q5, np.zeros(5), np.zeros(5))
    d = mujoco.MjData(m1)
    for a, v in zip(meta1["robots"][0]["qadr"][:5], q5):
        d.qpos[a] = v
    mujoco.mj_kinematics(m1, d)
    p = d.xpos[m1.body("r0_wristmount_mass").id]
    g = np.array([0.0, 0.0, -9.81])
    for i, jn in enumerate(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]):
        j = m1.joint(f"r0_{jn}").id
        expected = -float(np.dot(np.cross(p - d.xanchor[j], CAMERA_KG * g), d.xaxis[j]))      # torque the servo must supply
        assert (t1 - t0)[i] == pytest.approx(expected, abs=2e-4), f"{arm} {jn}: torque model moves by {(t1 - t0)[i]:.5f} N.m, the camera's moment is {expected:.5f}"
    assert abs((t1 - t0)[2]) > 1e-3 and abs((t1 - t0)[3]) > 1e-3, "the camera must load elbow and wrist"


# ---- the structural / anti-tip / torque models take the camera from the same source ----------------------------------------------------------------------------------------------
sys.path.insert(0, str(ROOT / "src" / "robot" / "analysis" / "structural"))
sys.path.insert(0, str(ROOT / "src" / "robot" / "analysis"))
HAND_EYE_POS = np.array(json.loads((ROOT / "calib" / "wrist_hand_eye.json").read_text())["T_gripper_cam"], float)[:3, 3]


def _camera_body(m):
    b = m.body("wrist_camera")
    assert b.mass[0] == pytest.approx(CAMERA_KG) and m.body(int(b.parentid[0])).name == "gripper"
    assert np.allclose(b.pos, HAND_EYE_POS, atol=1e-5), "the camera mass is not at the hand-eye camera centre"
    return b


def test_structural_models_of_the_follower_include_the_camera_and_the_leader_does_not():
    import loads
    m = loads.build_model("ext125")
    _camera_body(m)
    leader = loads.build_model("stock", payload=0.0, camera=False)
    assert not any((leader.body(i).name or "") == "wrist_camera" for i in range(leader.nbody)), "a leader arm has no camera"
    import torques
    _camera_body(torques.model_with_payload("ext125", 0.06))


def test_every_analysis_model_that_builds_a_follower_payload_takes_the_camera_from_the_one_source():
    """Static guard: a file that puts the payload on the gripper (a follower model) must also add the distal point masses, so a new study cannot leave the camera out again."""
    missing = []
    for f in sorted((ROOT / "src" / "robot" / "analysis").rglob("*.py")):
        t = f.read_text()
        if 'name="payload"' in t and "add_distal_point_masses" not in t:
            missing.append(str(f.relative_to(ROOT)))
    assert not missing, f"follower models without the camera point mass: {missing}"


# ---- every body the scene code adds with an explicit inertia has its centre of mass where intended ------------------------------------------------------------------------------
def test_every_explicit_inertia_in_the_scene_code_declares_its_com():
    """MjSpec leaves ipos equal to pos for a body given an explicit inertia, which puts the mass at twice its offset (the camera mass, the official mount's masses and the rail carriage all had it).
    Static guard: every line that sets `explicitinertial` in scene.py / wrist_hw.py must be followed within 3 lines by an `.ipos = ` assignment, or carry the marker `ipos-ok` (a deliberate offset)."""
    bad = []
    for f in (ROOT / "ik_chess" / "ik_chess" / "scene.py", ROOT / "src" / "robot" / "wrist_hw.py"):
        lines = f.read_text().splitlines()
        for i, l in enumerate(lines):
            if "explicitinertial" in l and "ipos-ok" not in l and not any(".ipos" in x for x in lines[i:i + 4]):
                bad.append(f"{f.name}:{i + 1}")
    assert not bad, f"explicit inertia without a declared COM: {bad}"


def test_the_rail_carriage_and_every_added_body_have_their_com_at_the_origin():
    L = layout_for(0.057, "long", two_robots=False, border=0.025).with_(rail_axis=(1.0, 0.0, -0.5, 0.5))
    m, _ = scene.build(L, arm="long", with_pieces=False)
    car = m.body("r0_carriage")
    assert car.mass[0] == pytest.approx(3.0) and np.allclose(car.ipos, 0.0, atol=1e-12), f"carriage COM offset {car.ipos}"
    m2, _ = _build("short")
    for i in range(m2.nbody):
        n = m2.body(i).name or ""
        if n.endswith(("_mass", "_carriage")):
            assert np.allclose(m2.body(i).ipos, 0.0, atol=1e-12), f"{n}: COM offset {m2.body(i).ipos}"
