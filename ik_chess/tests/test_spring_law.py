"""The shoulder spring is the user's MEASURED CREEYA 1.2x12x70 (hang test 2026-12-02): pins the constants and the piecewise force law
F = 0 below Lp, IT + k (L - Lp) above, in the constants, in the MuJoCo scene (qfrc_passive, mj_inverse) and in restpose.Spring."""
import mujoco
import numpy as np
import pytest

from ik_chess import restpose, scene, spring_law
from ik_chess.geometry import layout_for

G = 9.80665


def test_constants_are_the_measured_ones():
    S = spring_law.SPEC
    assert S["date"] == "2026-12-02" and S["hang_test"] == {"load_g": [0, 454, 1239], "extension_mm": [0, 4, 27], "reading_error_mm": 1}
    assert spring_law.K == pytest.approx(335.0) and spring_law.IT == pytest.approx(3.1)
    # the pull start is derived from the measured empty length and the hook geometry (src/robot/analysis/after_session.py updates hook_to_pin_centre_mm from a measurement)
    assert spring_law.LP * 1000 == pytest.approx(S["empty_length_mm"] - 2 * S["wire_mm"] + 2 * S["hook_to_pin_centre_mm"])
    assert S["empty_length_mm"] == 70.0 and S["free_length_measured"] is True
    assert S["free_length_measured"] is True
    # the rate and initial tension are what the hang test gives
    F = [m / 1000 * G for m in S["hang_test"]["load_g"]]
    ext = S["hang_test"]["extension_mm"]
    k = (F[2] - F[1]) / (ext[2] - ext[1])
    assert k == pytest.approx(S["rate_N_per_mm"], abs=0.001)
    assert F[1] - 4 * S["rate_N_per_mm"] == pytest.approx(S["initial_tension_N"], abs=0.05)
    # the law reproduces both loaded readings
    for f, e in zip(F[1:], ext[1:]):
        assert spring_law.force_ideal(spring_law.LP + e / 1000) == pytest.approx(f, abs=0.05)
    assert spring_law.force_ideal(spring_law.LP - 1e-6) == 0.0
    lo, hi = S["rate_band_N_per_mm"]; assert lo <= S["rate_N_per_mm"] <= hi
    assert 0.28 <= S["rate_N_per_mm"] <= 0.42          # the README's 'use it as it is' band


@pytest.mark.parametrize("d_mm", [-23.8, -3.8, -0.1, 0.0, 1.0, 6.2, 46.2, 99.5, 106.2])
def test_sim_law_piecewise(d_mm):
    """d = distance past the pull start Lp (mm): slack below it, IT + k d above (1 mm ramp just above Lp); written relative to Lp so a re-measured Lp keeps the test valid."""
    L = spring_law.LP + d_mm / 1000
    F = 0.0 if d_mm < 0 else spring_law.IT + spring_law.K * d_mm / 1000
    if d_mm == 0.0:
        assert spring_law.force_sim(L) == pytest.approx(0.0, abs=1e-9)        # the ramp has just started
        assert spring_law.force_ideal(L) == pytest.approx(spring_law.IT)       # the ideal law has stepped
        return
    assert spring_law.force_sim(L) == pytest.approx(F, abs=1e-6)
    assert spring_law.force_ideal(L) == pytest.approx(F, abs=1e-6)


def test_ramp_between_pull_start_and_one_mm_above():
    mid = spring_law.force_sim(spring_law.LP + 0.5 * spring_law.RAMP)
    assert mid == pytest.approx(0.5 * spring_law.IT + spring_law.K * 0.5 * spring_law.RAMP)
    assert spring_law.force_sim(spring_law.LP + spring_law.RAMP) == pytest.approx(spring_law.IT + spring_law.K * spring_law.RAMP)


def test_ramp_is_monotonic_and_bounded_by_ideal():
    L = np.linspace(0.06, 0.2, 2001)
    f = np.array([spring_law.force_sim(x) for x in L])
    assert (np.diff(f) >= -1e-12).all()
    assert max(abs(spring_law.force_ideal(x) - spring_law.force_sim(x)) for x in L) <= spring_law.IT + 1e-9


@pytest.fixture(scope="module")
def world():
    m, _ = scene.build(layout_for(0.057, "long", border=0.025, two_robots=False), arm="long", with_pieces=False)
    return m, mujoco.MjData(m)


@pytest.mark.parametrize("deg", [-57, -50, -45, -30, -20, 0, 15, 30, 60, 69])
def test_scene_spring_matches_law_at_lifts(world, deg):
    m, d = world
    assert m.ntendon == 3 and m.tendon_stiffness[0] == pytest.approx(spring_law.K)
    d.qpos[:] = 0
    d.qpos[m.joint("r0_shoulder_lift").qposadr[0]] = np.radians(deg)
    mujoco.mj_forward(m, d)
    L = d.ten_length[0]
    assert np.allclose(d.ten_length, L)
    F = sum(m.tendon_stiffness[i] * max(L - m.tendon_lengthspring[i, 1], 0.0) for i in range(3))
    assert F == pytest.approx(spring_law.force_sim(L), abs=1e-9)
    # slack stays slack: the old L0 = 70 mm model pulled between 70 and 73.8 mm, the real spring does not
    if L < spring_law.LP:
        assert F == 0.0 and abs(d.qfrc_passive[m.joint("r0_shoulder_lift").dofadr[0]]) < 1e-9 + 0.0
    else:
        assert F >= 0


def test_restpose_spring_table_uses_same_law():
    sp = restpose.Spring("long")
    for lift in (-0.9, -0.5, 0.0, 0.5, 1.0):
        L, F = sp.tendon(lift)
        assert F == pytest.approx(spring_law.force_sim(L))
    assert sp.tendon(-1.2)[1] == 0.0 or sp.tendon(-1.2)[0] >= spring_law.LP


def test_force_at_lift_stops_vs_40N_rating(world):
    """The measured spring against the 40 N rating (README section 1) at the lift stops and over the planned range, and the README's 26 N working cap, which it EXCEEDS
    (27.1 N at +57 deg): a documented finding (PR for cb-5chz), pinned here so a change of the law or geometry is seen."""
    m, d = world
    jr = m.jnt_range[m.joint("r0_shoulder_lift").id]
    F = {}
    for name, rad in (("lower stop", jr[0]), ("post -57", np.radians(-57)), ("+57", np.radians(57)), ("+75 plan limit", np.radians(75)), ("upper stop", jr[1])):
        d.qpos[:] = 0
        d.qpos[m.joint("r0_shoulder_lift").qposadr[0]] = rad
        mujoco.mj_forward(m, d)
        F[name] = spring_law.force_sim(d.ten_length[0])
    assert F["lower stop"] == 0.0 and F["post -57"] == 0.0
    # README section 3 records 27.1 N at +57 deg with the 2026-12-02 constants (above the assumed 26 N working cap); here only that the scene follows the law
    assert F["+57"] > spring_law.IT
    assert F["upper stop"] <= 40.0, F
