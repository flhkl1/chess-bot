"""play.py: reading the human's move from occupancy + colour, and the turn loop (stub session and engine, no MuJoCo)."""
import random
from pathlib import Path
from types import SimpleNamespace

import chess
import pytest

from real import board_reader as BR
from real import play as G
from real.safety import SafetyAbort
from real.session import PlanFailed


class Reader:
    """A perfect (or deliberately wrong) read of a physical board."""
    thr = 90.0

    def __init__(self, phys):
        self.phys, self.flip, self.drop = phys, set(), set()

    def read(self, img=None):
        out = {}
        for s, p in self.phys.piece_map().items():
            n = chess.square_name(s)
            if n in self.drop:
                continue
            white = p.color != (n in self.flip)
            out[n] = dict(L=180.0 if white else 30.0, conf=0.9)
        return out

    def white(self, s):
        return s["L"] > self.thr

    def calibrate(self, board, seen):
        pass

    def more(self, seen):
        self.rereads = getattr(self, "rereads", 0) + 1
        return {**self.read(), **seen}


def test_a_weak_box_covers_an_expected_piece_but_does_not_invent_one():
    r = Reader(chess.Board())
    b = chess.Board()
    seen = {n: dict(o) for n, o in r.read().items()}
    seen["g8"]["conf"] = 0.08                         # the turned knight: only a weak box
    seen["e4"] = dict(L=180.0, conf=0.07)             # a weak phantom on an empty square
    mm = G.compare(b, seen, r)
    assert [m[0] for m in mm] == ["e4"] and mm[0][2] == 0.25 and G.real(mm) == []


def test_calibrate_puts_the_threshold_between_the_darkest_white_and_the_lightest_black():
    r = BR.YoloColourReader.__new__(BR.YoloColourReader)
    r.thr = 136.0                     # where an unsupervised split put it on the 18:30 start position
    seen = {"a2": dict(L=108.0), "e1": dict(L=194.0), "h8": dict(L=70.0), "b8": dict(L=21.0)}
    r.calibrate(chess.Board(), seen)
    assert r.thr == 89.0 and r.white(seen["a2"]) and not r.white(seen["h8"])
    r.calibrate(chess.Board(), {"a2": dict(L=60.0), "h8": dict(L=70.0)})    # overlapping groups: keep the old one
    assert r.thr == 89.0


def test_a_clean_read_names_every_legal_move_with_a_margin():
    rnd = random.Random(1)
    b = chess.Board()
    for _ in range(60):                       # random game: every legal move of every position is read back exactly
        if b.is_game_over():
            break
        for mv in b.legal_moves:
            if mv.promotion not in (None, chess.QUEEN):
                continue
            phys = b.copy()
            phys.push(mv)
            ranked = G.rank_moves(b, Reader(phys).read(), Reader(phys))
            assert ranked[0][1] == mv and ranked[0][0] == 0
            assert len(ranked) == 1 or ranked[1][0] >= G.SURE_MARGIN
        b.push(rnd.choice(list(b.legal_moves)))


def test_castling_en_passant_and_captures_are_told_apart():
    for fen, uci in (("r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1", "e1g1"),
                     ("r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1", "e1c1"),
                     ("4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 2", "e5d6"),
                     ("4k3/8/3p1n2/4P3/8/8/8/4K3 w - - 0 1", "e5f6")):
        b = chess.Board(fen)
        mv = chess.Move.from_uci(uci)
        phys = b.copy()
        phys.push(mv)
        r = Reader(phys)
        ranked = G.rank_moves(b, r.read(), r)
        assert ranked[0][1] == mv and ranked[1][0] - ranked[0][0] >= 2, (fen, uci, ranked[:2])


class Twin:
    L = SimpleNamespace(tray_slots=lambda k: [None] * 12)


class Sess:
    """Stands in for Session: robot_move moves the 'physical' board (unless told to fail)."""

    def __init__(self, phys, fail=None):
        self.phys, self.fail, self.cfg, self.twin = phys, fail, SimpleNamespace(robot_color="black"), Twin()
        self.moves, self.events, self.rig, self.rec, self.homed, self.pending = [], [], {}, None, 0, None
        self.estop = SimpleNamespace(reset=lambda: None)

    def event(self, kind, **kw):
        self.events.append(kind)

    def robot_move(self, board, mv, offsets=None, verify=True, scan_offsets=None):
        self.scan_offsets = scan_offsets
        self.moves.append(mv.uci())
        if self.fail:
            self.pending = mv                   # the human finishes it by hand (the scripted prompt does)
            raise PlanFailed("no clear transport path") if self.fail == "plan" else SafetyAbort("cross-track: 10.2 mm")
        self.phys.push(mv)
        return SimpleNamespace(executed=True)

    def snap_home(self, board):
        self.homed += 1


class Engine:
    def __init__(self, ucis):
        self.ucis = list(ucis)

    def play(self, board, limit):
        return SimpleNamespace(move=chess.Move.from_uci(self.ucis.pop(0)))


def script(phys, human_moves, sess, answers=()):
    """input(): the 'human' moves the physical board before pressing Enter at 'Your move'; a move handed over by the
    robot is made on the physical board at the prompt that asks for it; a test never sits in the board check."""
    hm, ans = list(human_moves), list(answers)

    def ask(prompt):
        p = prompt.strip()
        if p.startswith("Your move"):
            if not hm:
                return "q"
            phys.push_uci(hm.pop(0))
            return ""
        if "on the board" in p or "goes back to its rest" in p:
            if sess.pending is not None:
                phys.push(sess.pending)
                sess.pending = None
            return ""
        if p.startswith("Put the board right"):
            return "q"
        return ans.pop(0) if ans else ""
    return ask


def run_game(tmp_path, human, robot, fail=None, answers=None, flip=()):
    phys = chess.Board()
    s = Sess(phys, fail)
    reader = Reader(phys)
    reader.flip = set(flip)
    log = []
    g = G.Game(s, chess.Board(), Engine(robot), 0.1, reader, script(phys, human, s, answers or ()), log.append, tmp_path)
    with pytest.raises(G.Stop):
        g.run()
    g.save()
    return g, s, log


def test_the_loop_reads_the_human_and_moves_the_robot(tmp_path):
    g, s, log = run_game(tmp_path, ["e2e4", "g1f3"], ["e7e5", "b8c6"])
    assert [m.uci() for m in g.board.move_stack] == ["e2e4", "e7e5", "g1f3", "b8c6"]
    assert s.moves == ["e7e5", "b8c6"]
    assert any("you played e4" in x for x in log) and any("you played Nf3" in x for x in log)
    assert "1. e4 e5 2. Nf3 Nc6" in (tmp_path / "game.pgn").read_text()


def test_a_move_the_planner_cannot_do_is_handed_to_the_human(tmp_path):
    g, s, log = run_game(tmp_path, ["e2e4"], ["e7e5"], fail="plan")
    assert any("make my move e5 for me by hand" in x for x in log)
    assert [m.uci() for m in g.board.move_stack] == ["e2e4", "e7e5"]


def test_an_abort_sends_the_arm_home_after_the_human_says_so(tmp_path):
    g, s, log = run_game(tmp_path, ["e2e4"], ["e7e5"], fail="abort")
    assert s.homed == 1 and any("STOPPED mid-move" in x for x in log)


def test_a_misread_square_asks_instead_of_guessing(tmp_path):
    # the read is wrong on e4 (a white pawn read as black): it fits no move exactly; Enter picks the best fit
    phys = chess.Board()
    s = Sess(phys)
    reader = Reader(phys)
    log = []
    answers = ["", ""]
    g = G.Game(s, chess.Board(), Engine(["e7e5"]), 0.1, reader, None, log.append, tmp_path)

    def ask(prompt):
        if prompt.lstrip().startswith("Your move"):
            if phys.move_stack:
                return "q"
            phys.push_uci("e2e4")
            reader.flip = {"e4", "d2"}
            return ""
        reader.flip = set()
        return answers.pop(0) if answers else ""
    g.ask = ask
    with pytest.raises(G.Stop):
        g.run()
    assert any("not sure what you played" in x for x in log)
    assert g.board.move_stack[0].uci() == "e2e4"


def test_a_full_graveyard_hands_the_capture_over(tmp_path):
    phys = chess.Board("rnbqkbnr/pppp1ppp/8/4p3/3P4/8/PPP1PPPP/RNBQKBNR b KQkq - 0 1")
    for sq in ("a2", "b2", "c2", "f2", "g2", "h2", "b1", "c1", "g1"):       # 9 white pieces already captured
        phys.remove_piece_at(chess.parse_square(sq))
    s = Sess(phys)
    g = G.Game(s, phys.copy(), Engine(["e5d4"]), 0.1, Reader(phys), lambda p: "", lambda *a: None, tmp_path)
    g.robot_move()
    assert s.moves == [] and g.board.move_stack[-1].uci() == "e5d4"


def test_moves_typed_at_the_prompt():
    b = chess.Board()
    assert G.parse_move(b, "e4").uci() == "e2e4"
    assert G.parse_move(b, "g1f3").uci() == "g1f3"
    assert G.parse_move(b, "nf3").uci() == "g1f3"
    assert G.parse_move(b, "e5") is None


# ---- cb-rix3: the planner plans with where every piece really stands ----------------------------------------------------
class XYReader(Reader):
    """A read that also gives each piece's measured xy (mm): its square centre (a1 at the origin, 27 mm squares) plus a scripted offset."""
    def __init__(self, phys, off=None):
        super().__init__(phys)
        self.off = off or {}

    def read(self, img=None):
        out = super().read(img)
        for n, o in out.items():
            dx, dy = self.off.get(n, (0.0, 0.0))
            o["xy_mm"] = [27.0 * (ord(n[0]) - 97) + dx, 27.0 * (int(n[1]) - 1) + dy]
        return out


def _xy_twin():
    L = SimpleNamespace(tray_slots=lambda k: [None] * 12, square=0.027,
                        square_xy=lambda n: __import__("numpy").array([0.027 * (ord(n[0]) - 97), 0.027 * (int(n[1]) - 1)]))
    return SimpleNamespace(L=L)


def test_piece_offsets_keeps_real_offsets_and_drops_unreliable_ones(tmp_path):
    phys = chess.Board()
    s = Sess(phys)
    s.twin = _xy_twin()
    rd = XYReader(phys, {"e2": (4.0, -3.0), "d2": (0.3, 0.0), "g1": (5.0, 0.0), "a2": (20.0, 0.0), "c2": (3.0, 3.0)})
    g = G.Game(s, phys.copy(), Engine([]), 0.1, rd, lambda p: "", lambda *a: None, tmp_path)
    seen = rd.read()
    seen["c2"]["conf"] = 0.05                                    # a weak box
    off = g.piece_offsets(seen)
    assert set(off) == {"e2"}, off                                # d2 under 0.5 mm, g1 a knight, a2 beyond 45 % of a square, c2 weak
    assert off["e2"] == pytest.approx((0.027 * 4 + 0.004, 0.027 * 1 - 0.003))


def test_the_robot_move_plans_with_the_measured_positions_of_the_pieces(tmp_path):
    """The start of the robot's own turn reads every piece and hands the twin the off-centre ones (before: offsets=None, every piece planned at its square centre)."""
    phys = chess.Board("rnbqkbnr/pppp1ppp/8/4p3/3P4/8/PPP1PPPP/RNBQKBNR b KQkq - 0 1")
    s = Sess(phys)
    s.twin = _xy_twin()
    rd = XYReader(phys, {"d4": (-3.5, 2.0), "d7": (2.0, 2.0)})
    g = G.Game(s, phys.copy(), Engine(["d7d5"]), 0.1, rd, lambda p: "", lambda *a: None, tmp_path)
    g.robot_move()
    assert s.moves == ["d7d5"]
    assert set(s.scan_offsets) == {"d4", "d7"}
    assert s.scan_offsets["d4"][0] == pytest.approx(0.027 * 3 - 0.0035)
