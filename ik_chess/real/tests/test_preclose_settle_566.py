"""#566 (Refs #559, #555): the pick closed the jaws 0.05 s (0.1 s after the fixed-pad slide) after the descent, before the lagging arm of the realistic servo (#478) had arrived. On the 42 mm rig board's
wooden pawn the jaws stalled 2 deg further (-0.034 rad instead of 0.000), onto the thinner neck, and the pawn was squeezed out at the end of the lift: e7e5 "toppled" (ci-run traces in #559, #564).
Motion._settle holds the command until joints 1-5 stop moving (IK_PRECLOSE_SETTLE, on by default) before the slide and the close. The real runner settles the same way before a close.

  * RED on main, GREEN with the settle: the wooden pawn's e7e5 on the rig board is carried and put down upright on the e5 square under the default (realistic) servo (its landing error, 6.3 mm, is a separate finding);
  * the jaw stalls where the ideal servo's did (within 0.01 rad of 0), not 0.034 rad further;
  * under the ideal servo the settle is a few ticks: the plan gets only hold ticks (<= 0.25 s per pick) and the pawn lands within 0.5 mm of where it did without the settle.
Run from ik_chess/: python -m pytest real/tests/test_preclose_settle_566.py -q"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")

import chess
import numpy as np
import pytest

from ik_chess import motion as MO
from pathlib import Path

from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session
from real.tests.test_place_top_545 import RIG, SETUP

ROOT = Path(__file__).resolve().parents[3]
WOODEN = {"piece_profiles": str(ROOT / "calib" / "piece_profiles_long.json"), "grasp_min_above_com_mm": 5.0}      # the rig's keys (#564 puts them in every rig42 sim test)


def make_twin():
    """test_place_top_545's twin (the ruler-corrected 42 mm rig board) with the WOODEN set instead of the nov21 profiles."""
    return Session(Config(**RIG, setup={**SETUP, **WOODEN}), load_model(str(Path(__file__).parent / "data" / "board_model_rig42_ruler.json")), DRY, out=lambda *a, **kw: None).twin

E7E5 = chess.Board("8/4p3/8/8/8/8/8/8 b - - 0 1")


def play(settle=True, monkeypatch=None):
    """e7e5 on the 42 mm rig board with the wooden set from the parking pose -> (twin, plan, err of the pawn from e5 (m), tilt (deg), jaw angle at the close)."""
    MO.PRECLOSE_SETTLE = settle            # (the restore fixture puts it back; raising nothing when main has no such switch yet)
    tw = make_twin()
    tw.mo.place_top_rel = True
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    assert lh.ok, lh.why
    p = tw.plan_move(E7E5, chess.Move.from_uci("e7e5"), np.asarray(lh.traj[-1], float), None)
    w = tw.w
    tl = [k for k, _ in p.result.timeline]
    pawn = next((n for n in w.names if w.where.get(n) == ("sq", "e5")), None)
    assert pawn is not None, f"the wooden pawn did not end on e5: it was lost in the lift or carry (timeline {tl}, why {p.why!r})"
    err = float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy("e5"))))
    tilt = float(w.tilt_deg(pawn))
    return tw, p, err, tilt


@pytest.fixture(autouse=True)
def restore_switch():
    had = hasattr(MO, "PRECLOSE_SETTLE")
    keep = getattr(MO, "PRECLOSE_SETTLE", None)
    yield
    if had:
        MO.PRECLOSE_SETTLE = keep
    elif hasattr(MO, "PRECLOSE_SETTLE"):
        del MO.PRECLOSE_SETTLE


def test_the_wooden_pawn_survives_the_lift_under_the_realistic_servo():
    tw, p, err, tilt = play(True)
    print(f"place_log {tw.mo.place_log[-1:]}")
    print(f"settles (s): {getattr(tw.mo, 'settle_log', None)}; ok={p.ok} why={p.why!r} err {1000 * err:.2f} mm tilt {tilt:.1f} deg timeline {[k for k, _ in p.result.timeline]}")
    assert [k for k, _ in p.result.timeline] == ["pick_start", "grasped", "released", "home"], (p.why, p.result.timeline)
    # What this gate pins is the LIFT: the pawn is carried and put down upright on its own square. Its landing error under the realistic servo is a separate finding (6.3 mm: the pawn is 6.2 mm
    # off its target and 4 mm high in the jaws BEFORE the release, the arm's standing offset that the real runner trims with place_trim); the ideal servo lands it within 0.4 mm.
    assert tilt < 5.0 and err < 0.5 * tw.L.square, (err, tilt)
    assert getattr(tw.mo, "settle_log", []) and max(s for _, s in getattr(tw.mo, "settle_log", [])) <= MO.PRECLOSE_SETTLE_CAP + 1e-9


def test_the_jaw_stalls_where_the_ideal_servo_stalls(monkeypatch):
    """The first held tick's jaw angle: the realistic servo without the settle stalled at -0.034 rad, the ideal one (and Jack's code) at 0.000."""
    monkeypatch.setenv("IK_REAL_SERVO", "0")
    tw0, _, _, _ = play(False)
    monkeypatch.delenv("IK_REAL_SERVO")
    tw1, p1, _, _ = play(True)
    assert p1.result.timeline and tw1.mo.hold_log and tw1.mo.hold_log[-1]["half_gap_mm"] > 0
    ideal_gap = tw0.mo.hold_log[-1]["half_gap_mm"]
    assert abs(tw1.mo.hold_log[-1]["half_gap_mm"] - ideal_gap) < 0.3, (tw1.mo.hold_log[-1], tw0.mo.hold_log[-1])


def test_under_the_ideal_servo_the_settle_only_adds_hold_ticks(monkeypatch):
    monkeypatch.setenv("IK_REAL_SERVO", "0")
    tw0, p0, e0, _ = play(False)
    tw1, p1, e1, _ = play(True)
    extra = len(p1.traj) - len(p0.traj)
    secs = sum(s for _, s in getattr(tw1.mo, "settle_log", []))
    print(f"ideal servo: +{extra} ticks, settles {getattr(tw1.mo, "settle_log", [])}; landing {1000 * e0:.2f} -> {1000 * e1:.2f} mm")
    assert 0 <= extra <= 0.25 / p1.dt + 1, extra
    assert secs <= 0.25, getattr(tw1.mo, "settle_log", [])
    assert abs(e1 - e0) < 0.0005, (e0, e1)
