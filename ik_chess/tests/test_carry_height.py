"""#109: the carry height follows the tallest piece on the carried piece's corridor (carry.py, Skills._corridor_ladder).
Pure-geometry tests (fast) and two simulated knight moves b1-d2: a king on c1 stands on the corridor (the knight must be lifted above it), the king on e1 does not
(the carry stays low). Run from ik_chess/: python -m pytest tests/test_carry_height.py -q"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import carry  # noqa: E402

KING = ("K", np.array([0.0, 0.0]), 0.012, 0.095)
PAWN = ("P", np.array([0.0, 0.0]), 0.010, 0.040)


def test_king_on_the_corridor_is_found_and_an_empty_corridor_is_not():
    poly = np.array([[-0.05, 0.02], [0.05, 0.02]])               # passes 20 mm beside the king: inside r_held 11 + r 12 + 6
    h, who = carry.corridor_height(poly, 0.011, [KING])
    assert (h, who) == (0.095, "K")
    h, who = carry.corridor_height(poly + np.array([0, 0.05]), 0.011, [KING])        # 70 mm away
    assert (h, who) == (0.0, None)


def test_tallest_piece_on_the_corridor_counts_not_the_tallest_on_the_board():
    far = ("K2", np.array([0.5, 0.5]), 0.012, 0.095)
    near = ("P", np.array([0.0, 0.01]), 0.010, 0.040)
    h, who = carry.corridor_height(np.array([[-0.05, 0.0], [0.05, 0.0]]), 0.011, [far, near])
    assert (h, who) == (0.040, "P")


def test_arc_must_pass_above_the_obstacle_by_the_margin():
    xs = np.linspace(-0.06, 0.06, 121)
    low = np.stack([xs, np.zeros_like(xs), np.full_like(xs, 0.100 - 0.030)], 1)      # TCP 70 mm: base (TCP - 30 mm gh) at 40 mm
    high = low + np.array([0, 0, 0.080])
    off = -0.030
    assert not carry.arc_clears(low, off, 0.0, 0.011, [KING])[0]
    assert carry.arc_clears(high, off, 0.0, 0.011, [KING])[0]
    ok, slack = carry.arc_clears(high, off, 0.0, 0.011, [KING])
    assert slack == pytest.approx(0.150 - 0.030 - 0.095 - carry.CARRY_MARGIN, abs=1e-9) or slack >= 0
    assert carry.arc_clears(low, off, 0.0, 0.011, [("far", np.array([0.3, 0.0]), 0.012, 0.095)])[0]      # not overlapped in plan view: no constraint


def _carry_of(fen, uci, slide=False):
    from ik_chess import motion
    from ik_chess.geometry import layout_for
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.vision import Refiner
    from ik_chess.world import SimWorld
    motion.CARRY_CORRIDOR = True
    motion.CARRY_SLIDE = slide
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=4))
    b = chess.Board(fen)
    pl.reset(b)
    pl.touch, pl.handled = {}, set()
    r = pl.play(b, chess.Move.from_uci(uci))
    assert r.ok, (r.phase, r.why)
    log = [e for m in mos for e in m.carry_log if e["label"] == "carry"]
    assert len(log) == 1, log
    return log[0], r


@pytest.fixture(autouse=True)
def _restore_flag():
    from ik_chess import motion
    old = (motion.CARRY_CORRIDOR, motion.CARRY_SLIDE)
    yield
    motion.CARRY_CORRIDOR, motion.CARRY_SLIDE = old


def test_king_in_the_corridor_lifts_high_and_an_empty_corridor_stays_low():
    hi, r_hi = _carry_of("4k3/8/8/8/8/8/8/1NK5 w - - 0 1", "b1d2")          # king c1 beside the knight's path
    lo, r_lo = _carry_of("4k3/8/8/8/8/8/8/1N2K3 w - - 0 1", "b1d2")         # king e1: nothing on the corridor
    # the corridor height is the REAL height of the king on it: the set's absolute size (polyhaven_staunton king 63.0 mm after #146: pieces no longer scale with the board), not the 95 mm / 80 mm of the scaled king
    # this assertion was written against (#204). The physical requirement is that the carried piece clears it, which the no-touch assertions below check on the executed stream.
    from ik_chess.geometry import layout_for
    king_mm = 1000.0 * layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton").piece_height("king")
    assert hi["corridor_piece"] is not None and abs(hi["corridor_h_mm"] - king_mm) < 0.5 and king_mm > 55.0, (hi, king_mm)
    assert hi["rungs_mm"][0] >= king_mm + 10.0, hi          # the lowest carry rung offered clears the king by more than CARRY_MARGIN (10 mm), TCP height above the board
    assert lo["corridor_piece"] is None, lo
    assert hi["peak_tcp_mm"] >= lo["peak_tcp_mm"] + 30, (hi, lo)
    assert not any(v > 0 for v in r_hi.touches.values()) and not any(v > 0 for v in r_lo.touches.values())


def test_slide_mode_on_a_clear_corridor_is_lower_than_the_arc_and_touches_nothing():
    arc, _ = _carry_of("4k3/8/8/8/8/8/8/1N2K3 w - - 0 1", "b1d2")
    sl, r = _carry_of("4k3/8/8/8/8/8/8/1N2K3 w - - 0 1", "b1d2", slide=True)
    assert sl["peak_tcp_mm"] <= arc["peak_tcp_mm"] - 5, (sl, arc)
    assert not any(v > 0 for v in r.touches.values())


# ---- a neighbour the path only moves away from is not on the corridor (stock board: e7-e5 beside the king on e8) --------------------------------------
def test_a_king_beside_the_start_that_the_path_moves_away_from_is_not_on_the_corridor():
    king = ("K", np.array([0.0, 0.02725]), 0.0138, 0.063)                  # one square behind the pawn: 27.25 mm centre distance, footprints 2.5 mm apart
    away = np.array([[0.0, 0.0], [0.0, -0.0545]])                          # e7 -> e5: forward, away from the king
    h, who = carry.corridor_height(away, 0.0105, [king])
    assert (h, who) == (0.0, None)
    toward = np.array([[0.0, 0.0], [0.0, 0.0545]])                         # the same push TOWARD the king: it is on the corridor
    assert carry.corridor_height(toward, 0.0105, [king])[1] == "K"


def test_a_king_beside_the_middle_of_the_path_still_counts_and_a_single_point_is_never_filtered():
    king = ("K", np.array([0.02725, 0.0]), 0.0138, 0.063)
    side = np.array([[0.0, 0.0545], [0.0, -0.0545]])                       # passes the king's square abreast: the minimum is in the middle of the path
    assert carry.corridor_height(side, 0.0105, [king])[1] == "K"
    assert carry.corridor_height(np.array([[0.0, 0.0]]), 0.0105, [king])[1] == "K", "a landing square keeps its neighbours"


def test_the_corridor_is_the_pieces_path_not_the_tcps():
    """The pad stands one piece radius + margin off the piece, so the TCP's path is shifted from the piece's by ~13 mm (stock board e7-e5: the d7 pawn was 'on the corridor' of the TCP path, not of the piece's)."""
    side = ("P", np.array([0.02725, 0.0]), 0.0105, 0.028)                  # the neighbouring file, level with the start
    piece_path = np.array([[0.0, 0.0], [0.0, -0.0545]])
    tcp_path = piece_path + np.array([0.013, 0.0])                         # the TCP stands 13 mm to the neighbour's side of the piece
    assert carry.corridor_height(tcp_path, 0.0105, [side])[1] == "P", "the TCP path alone passes within the footprint of the neighbour"
    assert carry.corridor_height(piece_path, 0.0105, [side])[0] == 0.0, "the piece's own path moves away from the neighbour"
    arc = np.stack([np.full(20, 0.013), np.linspace(0.0, -0.0545, 20), np.full(20, 0.040)], 1)         # TCP path at 40 mm
    assert not carry.arc_clears(arc, -0.020, 0.0, 0.0105, [side])[0], "judged from the TCP the 20 mm-high base seems to pass over the neighbour's 28 mm top"
    ok_shifted, _ = carry.arc_clears(arc, -0.020, 0.0, 0.0105, [side], off_xy=(-0.013, 0.0))
    assert ok_shifted, "with the piece's centre (TCP - 13 mm) the 20 mm base clears nothing it does not overlap"
