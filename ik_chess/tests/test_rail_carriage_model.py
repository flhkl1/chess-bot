"""Sim carriage model (#227): the slide joint carries the servo's speed / acceleration limits, a belt spring, and a V-wheel roll spring (docs/SIMUL_RAIL.md 3g, 3h).
The roll spring K defaults to the doc's need (7,500 N.m/rad); the bench test (#229, ik_chess/scripts/wheel_bench.py) supplies the measured value via Layout.rail_roll_k.
Run from ik_chess/ through dibs: python -m pytest tests/test_rail_carriage_model.py -q  (a world is about 1.5 GB)"""
import gc
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from test_rail_planner import b_layout  # noqa: E402



@pytest.fixture(autouse=True)
def _hop_mechanics_use_follow_mode(monkeypatch):
    """These tests exercise the carriage HOP itself (driver, speed and acceleration limits, belt compliance) to arbitrary points. The planner's default is the fixed station (the carriage never moves
    during a move), so the explicit-target hop is the legacy 'follow' mode here."""
    monkeypatch.setattr(Skills, "RAIL_MODE", "follow")

def world(**kw):
    L = b_layout(True).with_(**kw)
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    w.reset_arms()
    return w


def settle_roll(w, pan_rad, seconds=1.5):
    """Hold the arm stretched out with the shoulder pan at pan_rad (0 = along the rail, +-pi/2 = across it) and return the carriage roll (rad) at rest."""
    q = np.array(w.home_q[0], float).copy()
    q[0], q[1], q[2], q[3] = pan_rad, 0.2, 0.2, 0.0            # shoulder lift forward, elbow nearly straight: the arm sticks out
    w.servos[0].set_pose(q)
    for _ in range(int(seconds / w.m.opt.timestep)):
        mujoco.mj_step(w.m, w.d)
    r = w.meta["robots"][0]["rail"]
    car = w.m.body("r0_carriage").id
    ax = np.asarray(r["axis"] + (0.0,))
    arm_com = w.d.subtree_com[car]                                           # the carriage subtree = arm + carriage, centre of mass in the world
    lever = np.cross(arm_com - w.d.xpos[car], [0, 0, -1.0]) @ ax              # gravity moment about the rail axis per newton
    return float(w.d.qpos[r["roll_qadr"]]), float(lever * w.m.body_subtreemass[car] * 9.81)


def test_roll_joint_exists_and_defaults_to_the_design_value():
    w = world()
    r = w.meta["robots"][0]["rail"]
    assert r["roll_k"] == 7500.0 and r["roll_qadr"] is not None
    assert w.m.joint("r0_roll").stiffness[0] == 7500.0
    del w; gc.collect()


def test_arm_moment_rolls_the_carriage_and_a_stiffer_spring_reduces_it():
    out = {}
    for K in (7500.0, 30000.0):
        w = world(rail_roll_k=K)
        out[K] = (settle_roll(w, np.pi / 2), settle_roll(w, 0.0))        # across the rail, then along it
        del w; gc.collect()
    (across, M_across), (along, M_along) = out[7500.0]
    assert abs(M_across) > 1.0, f"the stretched pose should load the carriage by over 1 N.m, got {M_across}"
    assert abs(across - M_across / 7500.0) < 0.15 * abs(M_across / 7500.0) + 2e-5, (across, M_across / 7500.0, "roll must equal moment / K")   # the physics, not a made-up number
    assert abs(across) > 3 * abs(along), "the across pose must load the roll much more than the along pose"
    (stiff, M_stiff), _ = out[30000.0]
    assert abs(stiff) < 0.35 * abs(across), (out, "4x the stiffness should cut the roll to about a quarter")
    assert abs(across) < 5e-3                                              # milliradians: a 0.5 m lever moves the tip by millimetres, not centimetres


def test_rigid_when_k_is_zero():
    w = world(rail_roll_k=0.0)
    assert w.meta["robots"][0]["rail"]["roll_qadr"] is None
    del w; gc.collect()


def test_carriage_hop_obeys_the_servo_speed_and_acceleration_limits():
    w = world()
    log = []
    mo = Skills(w, 0, log=log.append)
    mo.rail_to(np.array([0.0, 0.0]) + np.array([0.0, 0.0]) + w.kins[0].pan0 + np.array([0.0, 0.3]))
    msg = next(m for m in log if m.startswith("rail:"))
    T = float(msg.split(" in ")[1].split(" s")[0])
    L = w.L
    D = 0.3
    T_ideal = D / L.rail_v_max + L.rail_v_max / L.rail_a_max
    assert abs(T - T_ideal) < 0.1, (T, T_ideal)
    assert abs(w.rail_x(0) - 0.3) < 0.003, "belt compliance left the carriage short"
    del w, mo; gc.collect()
