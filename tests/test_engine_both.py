"""Self-play in the closed loop (play_loop --engine-both): whose turn it is, when the game ends, and the way home with either runner."""
import sys
from pathlib import Path

import chess
import pytest

pytest.importorskip("torch")
pytest.importorskip("cv2")
ROOT = Path(__file__).resolve().parents[1]
for p in ("ik_chess", "src/robot", "src/closed_loop"):
    sys.path.insert(0, str(ROOT / p))
import play_loop as PL  # noqa: E402


def test_no_turn_is_a_persons_in_self_play():
    assert PL.person_side(True, False) is None
    assert all(c != PL.person_side(True, False) for c in (chess.WHITE, chess.BLACK))
    assert PL.person_side(False, True) == chess.WHITE
    assert PL.person_side(False, False) == chess.BLACK


def test_threefold_ends_self_play_only():
    b = chess.Board()
    for u in ["g1f3", "g8f6", "f3g1", "f6g8"] * 2:
        b.push_uci(u)
    assert PL.over(b, True).termination == chess.Termination.THREEFOLD_REPETITION
    assert PL.over(b, False) is None


def test_mate_ends_both():
    b = chess.Board()
    for u in ("f2f3", "e7e5", "g2g4", "d8h4"):
        b.push_uci(u)
    for claim in (True, False):
        assert PL.over(b, claim).termination == chess.Termination.CHECKMATE


def test_stop_when_only_for_a_runner_that_takes_it():
    def stop():
        return True
    assert PL.home_kw(lambda board=None: None, stop) == {}
    assert PL.home_kw(lambda board=None, stop_when=None: None, stop) == {"stop_when": stop}
    assert PL.home_kw(lambda board=None, stop_when=None: None, None) == {}


@pytest.mark.parametrize("extra", [["--human-white"], ["--sim-human", "e7e5"]])
def test_engine_both_refuses_a_person(monkeypatch, extra):
    monkeypatch.setattr(sys, "argv", ["play_loop.py", "dry", "--engine", "stockfish", "--engine-both", *extra])
    with pytest.raises(SystemExit, match="both sides"):
        PL.main()


def test_engine_both_still_needs_someone_at_the_robot(monkeypatch):
    monkeypatch.setattr(sys, "argv", ["play_loop.py", "play", "--engine", "stockfish", "--engine-both"])
    with pytest.raises(SystemExit, match="i-am-at-the-robot"):
        PL.main()
