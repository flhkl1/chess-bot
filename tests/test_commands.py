"""Text commands -> the checkpoint's prompt, with the king's square tracked between moves."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
from commands import CommandError, KingTracker, parse  # noqa: E402


@pytest.mark.parametrize("text,want", [
    ("Move the king to b3", ("move", None, "b3")),
    ("move king to B3.", ("move", None, "b3")),
    ("Move the king from e2 to e4", ("move", "e2", "e4")),
    ("king e2 e4", ("move", "e2", "e4")),
    ("e2-e4", ("move", "e2", "e4")),
    ("b3", ("move", None, "b3")),
    ("the king is on e4", ("set", None, "e4")),
    ("king at h8", ("set", None, "h8")),
    ("where is the king?", ("where", None, None)),
    ("quit", ("quit", None, None)),
])
def test_parse(text, want):
    assert parse(text) == want


@pytest.mark.parametrize("text", ["move the queen to b3", "move the king to i9", "dance", ""])
def test_parse_rejects(text):
    with pytest.raises(CommandError):
        parse(text)


def test_tracker_fills_the_source_and_remembers(tmp_path):
    t = KingTracker(tmp_path / "king.json")
    assert t.square is None
    with pytest.raises(CommandError, match="where the king is"):
        t.prompt_for(parse("Move the king to b3"))
    t.square = "e2"
    assert t.prompt_for(parse("Move the king to b3")) == ("Move the king from e2 to b3", "e2", "b3")
    t.moved("e2", "b3")
    assert KingTracker(tmp_path / "king.json").square == "b3"  # persisted


def test_tracker_rejects_a_no_op_and_a_wrong_source(tmp_path):
    t = KingTracker(tmp_path / "king.json")
    t.square = "e2"
    with pytest.raises(CommandError, match="already"):
        t.prompt_for(parse("king to e2"))
    with pytest.raises(CommandError, match="e2"):
        t.prompt_for(parse("Move the king from d1 to d2"))
