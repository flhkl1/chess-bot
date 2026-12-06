"""One source of truth for 'which square is this piece on' (found by the grasp agent's #192 band sweep, 2026-11-24).

`SimWorld.setup(board)` re-assigns body names by square index (pool sorted by name), while `meta["piece_start"]` keeps the names scene.build gave the start position, so after `setup(chess.Board())`
`piece_start[n]` was NOT where body n stands (w_P_3 labelled e2, standing on d2). Consumers that treat piece_start as the current square (band.py, test_world_put, test_board_penetration, metrology_sim) put a test
piece on top of its neighbour and contaminated every #192 band sweep.

Invariant, for every way a world is built: every body that the world says is on a square stands on that square, measured from the body's actual position (`L.square_of_xy(w.pos(n))`).
The world's claims are `w.where[n]`, `w.meta["piece_start"][n]` for the start position, and the `{square: name}` map that `setup` returns. `w.square_of(n)` is the one accessor (from the actual position).
Each case builds one world (about 1 GB, 1-2 min): run through dibs with MUJOCO_GL=osmesa."""
import sys
from pathlib import Path

import chess
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

# (arm, square m, piece_set or None, two_robots, robot_white)
CASES = [
    pytest.param("long", 0.057, "polyhaven_staunton", True, True, id="long-polyhaven-2robots-robot_white"),
    pytest.param("long", 0.057, "polyhaven_staunton", True, False, id="long-polyhaven-2robots-robot_black"),
    pytest.param("extended", 0.040, None, False, False, id="extended-default-1robot-robot_black"),
    pytest.param("stock", 0.030, None, False, True, id="stock-default-1robot-robot_white"),
    pytest.param("long", 0.057, None, True, False, id="long-default-2robots-robot_black"),
]
FENS = {
    "after_exd5_capture": "rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2",
    "two_white_queens_promotion": "1Q6/Q5k1/8/8/8/8/1p6/K7 w - - 0 1",
    "black_promoted_queen_and_rooks": "r3k2r/8/8/8/8/8/1p4pp/R3K2R b KQkq - 0 1",
}


def _world(arm, sq, pset, two, rw):
    kw = {"piece_set": pset} if pset else {}
    L = layout_for(sq, arm, two_robots=two, border=0.025, robot_white=rw, **kw)
    return SimWorld(L, seed=5, arm=arm, offset_frac=0.10, knight_tidy=True)


def _actual(w, n):
    return w.L.square_of_xy(w.pos(n)[:2])


def wrong_places(w, claims):
    """[(name, claimed square, actual square)] for every claim that the body's position contradicts."""
    return [(n, sq, _actual(w, n)) for n, sq in claims.items() if sq is not None and _actual(w, n) != sq]


def world_claims(w):
    return {n: wh[1] for n, wh in w.where.items() if wh[0] == "sq"}


@pytest.mark.parametrize("arm,sq,pset,two,rw", CASES)
def test_every_claimed_square_is_where_the_body_stands(arm, sq, pset, two, rw):
    w = _world(arm, sq, pset, two, rw)
    # fresh world (scatter): where AND piece_start agree with the positions
    assert wrong_places(w, world_claims(w)) == [], "fresh world: where[] vs positions"
    assert wrong_places(w, w.meta["piece_start"]) == [], "fresh world: meta['piece_start'] vs positions"
    w.scatter(0.2)
    assert wrong_places(w, world_claims(w)) == [] and wrong_places(w, w.meta["piece_start"]) == [], "after scatter"
    # setup of the start position: the names keep their start squares (this is the bug: w_P_3 labelled e2, standing on d2)
    s2n = w.setup(chess.Board())
    assert wrong_places(w, w.meta["piece_start"]) == [], "setup(start position): meta['piece_start'] vs positions"
    assert wrong_places(w, world_claims(w)) == [], "setup(start position): where[] vs positions"
    assert wrong_places(w, {n: s for s, n in s2n.items()}) == [], "setup(start position): returned {square: name}"
    # the accessor reads the actual position
    for n in w.names:
        assert w.square_of(n) == _actual(w, n)


@pytest.mark.parametrize("arm,sq,pset,two,rw", CASES[:2] + CASES[3:4])
@pytest.mark.parametrize("fen_id", sorted(FENS))
def test_setup_of_a_position_puts_each_body_on_its_claimed_square(arm, sq, pset, two, rw, fen_id):
    w = _world(arm, sq, pset, two, rw)
    board = chess.Board(FENS[fen_id])
    s2n = w.setup(board)
    assert wrong_places(w, {n: s for s, n in s2n.items()}) == []
    assert wrong_places(w, world_claims(w)) == []
    assert set(s2n) == {chess.square_name(s) for s in board.piece_map()}
    for s, pc in board.piece_map().items():                       # the body on each square is the right colour and type
        n = s2n[chess.square_name(s)]
        assert (w.white[n], w.typ[n]) == (pc.color, pc.symbol().upper()), (chess.square_name(s), n)
        assert w.square_of(n) == chess.square_name(s)
    on_board = set(s2n.values())
    for n in set(w.names) - on_board:                              # captured / spare bodies are on no board square
        assert w.square_of(n) is None, (n, w.square_of(n))
