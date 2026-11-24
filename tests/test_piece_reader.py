import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "pieces"))
import reader  # noqa: E402


def test_registry_and_paths(monkeypatch):
    monkeypatch.delenv("CHESS_PIECE_READER", raising=False)
    assert reader.READERS["default"]["arch"] == "bb:dinov2_l" and reader.READERS["fast"]["arch"] == "bb:dinov2_b"
    assert reader.checkpoint_path().parts[-3:] == ("pieces", "dinov2_l_combined", "squares.pt")
    assert reader.checkpoint_path("fast").parts[-2] == "dinov2_b_combined"
    monkeypatch.setenv("CHESS_PIECE_READER", "fast")
    assert reader.checkpoint_path().parts[-2] == "dinov2_b_combined"


def test_unknown_and_missing(monkeypatch, tmp_path):
    with pytest.raises(KeyError):
        reader.checkpoint_path("huge")
    monkeypatch.setattr(reader, "ROOT", tmp_path)
    with pytest.raises(FileNotFoundError, match="get_checkpoint.sh --pieces fast"):
        reader.load_reader("fast")


def test_gitignored():
    assert "checkpoints/" in (Path(__file__).resolve().parents[1] / ".gitignore").read_text()
