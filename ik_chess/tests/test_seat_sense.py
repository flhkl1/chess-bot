"""IK_SEAT with the real-arm sensing (IK_SEAT_SENSE=load: descending joints' load / tracking-error rise, no simulator piece height or contact in the decision).
(1) a pawn that is already on the board when the descent starts: the load rise is sensed at once and the press stops well within the 5 mm cap;
(2) contact is never sensed (threshold out of reach): the descent aborts cleanly at the cap and the move still completes.
Run from ik_chess/: python -m pytest tests/test_seat_sense.py -q"""
import sys
from pathlib import Path

import chess
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.vision import Refiner  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _play_e4(monkeypatch, f_thr, e_thr, types=("pawn",)):
    monkeypatch.setattr(motion, "SEAT_TYPES", types)
    monkeypatch.setattr(motion, "SEAT", True)
    monkeypatch.setattr(motion, "SEAT_SENSE", "load")
    monkeypatch.setattr(motion, "SEAT_PRESS", 0.002)
    monkeypatch.setattr(motion, "SEAT_F_THR", f_thr)
    monkeypatch.setattr(motion, "SEAT_E_THR", e_thr)
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=7))
    pl.adjust = True
    b = chess.Board()
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci("e2e4"))
    return r, [x for m in mos for x in m.seat_log]


def test_load_seat_stops_within_the_cap_for_a_seated_piece(monkeypatch):
    r, seats = _play_e4(monkeypatch, motion.SEAT_F_THR, motion.SEAT_E_THR)
    assert r.ok, (r.phase, r.why)
    assert seats, "no seat was run"
    s = seats[0]
    assert s["mode"] == "load" and s["sensed"], s
    assert s["below_mm"] <= 5.0 and s["ticks"] < s["of"], s          # stopped by the sensed load, not by the cap
    assert not r.drag, r.drag


def test_load_seat_without_sensed_contact_aborts_at_the_cap(monkeypatch):
    r, seats = _play_e4(monkeypatch, 1e6, 1e6)                       # nothing can exceed these thresholds
    assert r.ok, (r.phase, r.why)
    assert seats and all(not s["sensed"] and s["ticks"] == s["of"] and s["below_mm"] <= 5.0 for s in seats), seats


def test_seat_types_default_is_king_only(monkeypatch):
    """With IK_SEAT_TYPES at its default (king) a pawn move runs no seat at all."""
    r, seats = _play_e4(monkeypatch, motion.SEAT_F_THR, motion.SEAT_E_THR, types=motion.SEAT_TYPES)
    assert r.ok, (r.phase, r.why)
    assert motion.SEAT_TYPES == ("king",) and not seats, seats
