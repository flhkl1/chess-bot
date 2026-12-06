"""#220's last item: a piece HELD in the gripper rides a carriage hop at the servo's limits (0.07 m/s, 0.4 m/s2) without slipping or tilting past the carry-stability limits.
Limits: ik_chess/simtest/band_table.py MAX_SLIP_MM / in-grasp rotation 5 deg (grasp agent, PR #217; PROVISIONAL, imported when that PR is on this branch, otherwise the same values are used here),
and the lateral acceleration the grip tolerates from ik_chess/timelaw.HeldPiece (a_shear, a_tip). Slip = the piece's displacement in the GRIPPER frame during the hop (arm held still).
Run from ik_chess/ through dibs: python -m pytest tests/test_rail_carry_hop.py -q  (a world is about 1.5 GB)"""
import gc
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from test_rail_planner import b_layout  # noqa: E402

try:                                       # the grasp agent's gating limits (PR #217): slip in the gripper frame, in-grasp rotation of the piece's vertical axis
    from ik_chess.simtest import band_table as _bt
    MAX_SLIP_MM = float(getattr(_bt, "MAX_SLIP_MM", 8.0))
    MAX_GRASP_ROT_DEG = float(getattr(_bt, "MAX_GRASP_ROT_DEG", 5.0))
    LIMITS_FROM = "band_table"
except ImportError:                       # PR #217 not merged yet: its provisional values (8 mm slip, 5 deg in-grasp rotation)
    MAX_SLIP_MM, MAX_GRASP_ROT_DEG, LIMITS_FROM = 8.0, 5.0, "provisional copy (band_table.py is on PR #217)"


def hop_with_held_knight(a, v, noslip=None, jaw_mu=None):
    import os
    if noslip is not None:
        os.environ["IK_NOSLIP"] = str(noslip)           # read when the scene is built (scene.py): MuJoCo's soft-contact creep is an artifact that noslip removes (#260)
    L = b_layout(True)
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0, jaw_mu=jaw_mu)
    b = chess.Board()
    w.setup(b)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    mo.RAIL_A, mo.RAIL_V = a, v
    name = next(n for n, wh in w.where.items() if wh == ("sq", "g1"))
    mo.pick(name, np.asarray(L.square_xy("g1"), float))
    assert mo.held == name
    gb = w.meta["robots"][0]["gbody"]

    def in_gripper():
        R, p = w.d.xmat[gb].reshape(3, 3), w.d.xpos[gb]
        return R.T @ (w.pos(name) - p)

    def axis_in_gripper():
        return w.d.xmat[gb].reshape(3, 3).T @ w.mat(name)[:, 2]          # the piece's vertical axis in the gripper frame

    p0, tilt0, z0 = in_gripper(), w.tilt_deg(name), axis_in_gripper()
    rec = dict(slip=0.0, tilt=tilt0, rot=0.0, x0=w.rail_x(0))
    tick = mo.srv.tick

    def spy(*args, **kw):
        out = tick(*args, **kw)
        rec["slip"] = max(rec["slip"], float(np.linalg.norm(in_gripper() - p0)) * 1000.0)
        rec["tilt"] = max(rec["tilt"], w.tilt_deg(name))
        rec["rot"] = max(rec["rot"], float(np.degrees(np.arccos(np.clip(axis_in_gripper() @ z0, -1, 1)))))
        return out
    mo.srv.tick = spy
    mo.rail_to(np.asarray(L.square_xy("b3"), float))          # carry hop with the piece in the jaws
    mo.srv.tick = tick
    rec["moved_m"] = abs(w.rail_x(0) - rec["x0"])
    rec["held"] = mo.held == name
    rec["tilt0"] = tilt0
    mass = float(w.m.body_mass[w.bid[name]])
    del w, mo
    if noslip is not None:
        os.environ.pop("IK_NOSLIP", None)
    gc.collect()
    return rec, mass


def test_held_piece_slip_and_tilt_at_the_servo_limits_stay_under_the_carry_limits():
    """With the soft-contact creep removed (IK_NOSLIP=5, the sim's accurate-friction setting): measured 0.7 mm slip, held for the whole 5.7 s (world tilt 12.6-13.7 deg, which includes the planner's 15 deg approach tilt: that is why the gate is the in-grasp rotation)."""
    rec, mass = hop_with_held_knight(0.4, 0.07, noslip=5)
    assert rec["moved_m"] > 0.1, "the carriage never hopped"
    assert rec["held"], "the piece left the gripper"
    assert rec["slip"] <= MAX_SLIP_MM, (rec, LIMITS_FROM)
    assert rec["rot"] <= MAX_GRASP_ROT_DEG, (rec, LIMITS_FROM)         # in-grasp rotation, NOT the world tilt (which includes the planner's approach tilt)


def test_held_piece_survives_the_servo_hop_at_the_default_contact_model():
    rec, mass = hop_with_held_knight(0.4, 0.07)
    assert rec["held"] and rec["slip"] <= MAX_SLIP_MM and rec["rot"] <= MAX_GRASP_ROT_DEG, rec


def test_servo_acceleration_is_well_under_what_the_grip_tolerates():
    """Derivation of the margin (from the physics, not from the result).
    HeldPiece.a_shear = 2 mu F_grip / m / SAFETY: the lateral acceleration at which the two pads' friction (mu 0.3, grip_n per pad) is just overcome, already divided by timelaw.SAFETY.
    HeldPiece.a_tip   = g r_base / h_cog / SAFETY: the acceleration that tips a piece about its base edge (r_base, CoG height h_cog), already divided by SAFETY.
    So each limit already has the time law's safety factor. On top we require 2x because the commanded 0.4 m/s2 is the PLAN: the real carriage hangs on a belt spring (24 N/mm) and the servo's
    velocity loop, and its peak acceleration at the ramp corners can overshoot the plan by up to about a factor of 2. Hence: 2 * rail_a_max < min(a_shear, a_tip). Pieces: a pawn, a knight-sized and a king-sized piece (a heavier piece has a lower a_shear; a taller one a lower a_tip). Measured ratio is printed in the assertion message."""
    from ik_chess.timelaw import HeldPiece, SAFETY
    L = b_layout(True)
    OVERSHOOT = 2.0
    worst = []
    for mass, r_base, h_cog in ((0.012, 0.012, 0.030), (0.025, 0.014, 0.040), (0.045, 0.016, 0.060)):     # pawn, knight-ish, king: heavier = lower a_shear; taller = lower a_tip
        hp = HeldPiece(mass=mass, cog_local=np.zeros(3), r_base=r_base, h_cog=h_cog)
        lim = min(hp.a_shear, hp.a_tip)
        worst.append((mass, round(hp.a_shear, 2), round(hp.a_tip, 2), round(lim / L.rail_a_max, 1)))
        assert OVERSHOOT * L.rail_a_max < lim, (worst, f"SAFETY={SAFETY}, mu={hp.mu}, grip_n={hp.grip_n}")


def test_the_check_has_teeth_a_violent_hop_slips_more_than_the_servo_hop():
    """A check that never fails proves nothing: with a WEAK grip the violent hop must slip more than the servo hop, and by more than the carry limit the real check enforces.
    With the stiff pads of #364 at the rubber-band friction 0.8 even a 25 m/s2 hop does not move the knight in the jaws (slip 0.657 mm at every hop strength from 0.4 to 25 m/s2, dibs 9812), so the old hops (0.4 and 6 m/s2 at the
    default friction) can no longer tell a violent hop from a calm one. The grip is therefore weakened on purpose (pad friction 0.1): measured with the stiff pads (dibs 10061) the calm hop (0.4 m/s2, 0.07 m/s) slips 2.68 mm and keeps
    the knight (inside MAX_SLIP_MM), a 6 m/s2 hop still 2.67 mm, and the violent hop (25 m/s2, 2 m/s) throws it out of the jaws (slip 305 mm, in-grasp rotation 76 deg). The comparison and the carry limits are not relaxed."""
    calm, _ = hop_with_held_knight(0.4, 0.07, noslip=5, jaw_mu=0.1)
    harsh, _ = hop_with_held_knight(25.0, 2.0, noslip=5, jaw_mu=0.1)
    assert calm["slip"] <= MAX_SLIP_MM, (calm, "the weak grip must still hold the calm servo hop")
    assert harsh["slip"] >= calm["slip"] - 1e-6, (calm, harsh)
    assert harsh["slip"] > MAX_SLIP_MM, (calm, harsh, "the violent hop must slip beyond the carry limit: the check has teeth")
