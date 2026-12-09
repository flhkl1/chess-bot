"""real/match: the referee's reading of a move, and the match loop against fakes (no MuJoCo, no rig)."""
import chess
import pytest

from real.match import fakes as F
from real.match.contracts import Seen, Stop
from real.match.loop import Match
from real.match.referee import Referee, infer, mismatches, parse_move


def read_of(board, drop=(), flip=()):
    return {chess.square_name(s): Seen(white=(p.color == chess.WHITE) != (chess.square_name(s) in flip))
            for s, p in board.piece_map().items() if chess.square_name(s) not in drop}


def after(board, *ucis):
    b = board.copy()
    for u in ucis:
        b.push_uci(u)
    return b


@pytest.mark.parametrize("fen,uci", [
    (chess.STARTING_FEN, "e2e4"),
    (chess.STARTING_FEN, "g1f3"),
    ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "e4d5"),               # a capture
    ("r3k2r/pppqbppp/2np1n2/4p3/2B1P1b1/2NP1N2/PPPQ1PPP/R3K2R w KQkq - 0 1", "e1g1"),      # castling short
    ("r3k2r/pppqbppp/2np1n2/4p3/2B1P1b1/2NP1N2/PPPQ1PPP/R3K2R w KQkq - 0 1", "e1c1"),      # castling long
    ("rnbqkbnr/ppp1p1pp/8/3pPp2/8/8/PPPP1PPP/RNBQKBNR w KQkq f6 0 3", "e5f6"),              # en passant
    ("8/4P1k1/8/8/8/8/6K1/8 w - - 0 1", "e7e8q"),                                           # promotion, read as a queen
])
def test_infer_reads_the_move(fen, uci):
    b = chess.Board(fen)
    inf = infer(b, read_of(after(b, uci)))
    assert inf.move == chess.Move.from_uci(uci) and inf.cost == 0


def test_infer_sees_nothing_on_an_unchanged_board():
    b = chess.Board()
    inf = infer(b, read_of(b))
    assert inf.move is None and inf.seen_nothing


def test_infer_is_not_sure_when_two_moves_fit():
    b = chess.Board()
    seen = read_of(after(b, "e2e4"))
    seen["e3"] = Seen(white=True)                          # a white piece read on e3 AND e4: e2e3 and e2e4 fit equally well
    inf = infer(b, seen)
    assert inf.move is None and not inf.seen_nothing and inf.ranked[0][0] == inf.ranked[1][0]


def test_one_bad_square_is_tolerated():
    b = chess.Board()
    seen = read_of(after(b, "e2e4"), flip=("a8",))
    inf = infer(b, seen)
    assert inf.move == chess.Move.from_uci("e2e4")


def test_mismatches_name_the_square():
    b = chess.Board()
    mm = mismatches(b, read_of(b, drop=("b8",)))
    assert [m.square for m in mm] == ["b8"]


def test_parse_move():
    b = chess.Board()
    assert parse_move(b, "nf3") == chess.Move.from_uci("g1f3")
    assert parse_move(b, "e2e4") == chess.Move.from_uci("e2e4")
    assert parse_move(b, "Ke2") is None


def test_referee_tray_holds_the_robots_captures_in_order():
    ref = Referee(chess.BLACK)
    for u in ("e2e4", "d7d5", "e4d5", "d8d5", "b1c3", "d5a2"):
        ref.push(chess.Move.from_uci(u))
    assert ref.tray == [(True, "P"), (True, "P")]          # the robot (black) took two white pawns; white's capture is not in its tray


FOOLS_MATE_HUMAN, FOOLS_MATE_ROBOT = ["f2f3", "g2g4"], ["e7e5", "d8h4"]


def match(human_moves=FOOLS_MATE_HUMAN, robot_moves=FOOLS_MATE_ROBOT, hands=None, eyes_kw=None, typed=False, now=None):
    w = F.World()
    human = F.ScriptedHuman(w, human_moves, typed=typed)
    hands = hands or F.PerfectHands()
    m = Match(Referee(chess.BLACK), F.ScriptedEngine(robot_moves), F.TruthEyes(w, **(eyes_kw or {})), F.WorldHands(hands, w), human,
              **({"now": now} if now else {}))
    return m, w, human, hands


def test_a_whole_game_ends_in_mate():
    m, w, human, _ = match()
    out = m.run()
    assert out is not None and out.winner == chess.BLACK
    assert w.board.fen() == m.ref.board.fen()
    assert len(m.timings) == 2 and not any(t.by_hand or t.retried for t in m.timings)


def test_typed_moves_need_no_read():
    m, w, human, _ = match(typed=True)
    assert m.run().winner == chess.BLACK


def test_a_missed_pick_is_retried_once():
    m, w, human, hands = match(hands=F.PerfectHands(miss={0}))
    m.run()
    assert m.timings[0].retried and not m.timings[0].by_hand
    assert [c[0] for c in hands.calls] == ["e7e5", "e7e5", "d8h4"]


def test_a_move_the_arm_cannot_make_is_made_by_hand():
    m, w, human, hands = match(hands=F.PerfectHands(fail={0}))
    out = m.run()
    assert out.winner == chess.BLACK and m.timings[0].by_hand
    assert any("Please make my move e5" in t for t in human.tasks)


def test_a_stuck_move_whose_arm_finds_no_way_back_is_reported_and_the_match_goes_on():
    """12-07, 2. c4: the escape found no way back to rest and the game died. Now the human is told, the arm tries once more, and the
    move is made by hand."""
    m, w, human, hands = match(hands=F.PerfectHands(stuck={0}, no_way_back=1))
    out = m.run()
    assert out.winner == chess.BLACK and m.timings[0].by_hand
    assert hands.recovers == 2
    assert any("could not find its way back to rest" in t for t in human.tasks)


def test_the_robots_tray_reaches_the_hands():
    m, w, human, hands = match(["e2e4", "e4d5", "b1c3"], ["d7d5", "d8d5", "d5a2"])
    with pytest.raises(StopIteration):
        m.run()
    assert hands.calls[-1] == ("d5a2", ((True, "P"),))   # the second capture knows the first is in the tray


def test_the_clock_counts_from_the_handover():
    t = iter(range(0, 1000, 4))                            # every reading of the clock is 4 s later
    m, *_ = match(now=lambda: next(t))
    m.run()
    assert all(x.total_s >= 8 for x in m.timings) and all(x.over_cap == (x.total_s > 10) for x in m.timings)


def test_q_stops_the_match():
    class Quitter(F.ScriptedHuman):
        def wait_turn(self, board):
            raise Stop("q")
    w = F.World()
    m = Match(Referee(chess.BLACK), F.ScriptedEngine([]), F.TruthEyes(w), F.PerfectHands(), Quitter(w, []))
    with pytest.raises(Stop):
        m.run()


def test_the_tour_visits_every_other_square_in_short_hops():
    from real.match.tour import serpentine
    order = serpentine("e5")
    assert len(order) == 63 and len(set(order)) == 63 and "e5" not in order
    hops = [chess.square_distance(chess.parse_square(a), chess.parse_square(b)) for a, b in zip(["e5"] + order, order)]
    assert max(hops) <= 7 and sum(h == 1 for h in hops) >= 55


class _Grid:
    """A square layout: a1 at (0, 0), files along x, ranks along y, 27.25 mm squares."""
    square = 0.02725

    def square_xy(self, name):
        s = chess.parse_square(name)
        return (chess.square_file(s) * self.square, chess.square_rank(s) * self.square)


def test_landing_aims_against_the_measured_error():
    import numpy as np
    from real.match.landing import Landing
    L = _Grid()
    err = {n: (0.001 * (chess.square_file(chess.parse_square(n)) - 3.5), 0.002) for n in chess.SQUARE_NAMES if n != "d4"}
    ld = Landing(err, L)
    assert np.allclose(ld.aim(L.square_xy("h8")), np.asarray(L.square_xy("h8")) - (0.0035, 0.002))
    mid = 0.5 * (np.asarray(L.square_xy("a1")) + np.asarray(L.square_xy("b1")))
    assert np.allclose(ld.e(mid), (-0.003, 0.002))                         # bilinear between a1 (-3.5 mm) and b1 (-2.5 mm)
    assert np.allclose(ld.e(L.square_xy("d4")), (-0.0005, 0.002), atol=1e-4)  # unmeasured: its neighbours' mean
