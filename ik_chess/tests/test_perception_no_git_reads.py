"""The perception bridge modules load reader2 / capture_format from the working tree only: no `git show origin/<branch>` fallback (a deleted branch turned a gate red).
When the module is missing they fail loudly with FileNotFoundError, and never shell out to git."""
import importlib
import subprocess
from pathlib import Path

import pytest

from ik_chess.perception import capture, reader_bridge


def _boom(*a, **k):
    raise AssertionError(f"perception shelled out: {a}")


def test_reader_module_never_shells_out_and_fails_loudly(monkeypatch, tmp_path):
    monkeypatch.setattr(subprocess, "run", _boom)
    monkeypatch.setattr(reader_bridge, "ROOT", tmp_path)
    monkeypatch.setattr(reader_bridge, "_MOD", None)
    monkeypatch.delenv("READER_VIEW", raising=False)
    with pytest.raises(FileNotFoundError):
        reader_bridge.reader_module()


def test_capture_format_never_shells_out_and_fails_loudly(monkeypatch, tmp_path):
    monkeypatch.setattr(subprocess, "run", _boom)
    monkeypatch.delenv("CAPTURE_FORMAT", raising=False)
    monkeypatch.setattr(capture, "__file__", str(tmp_path / "a" / "b" / "c" / "capture.py"))
    with pytest.raises(FileNotFoundError):
        capture.capture_format()


def test_present_in_the_working_tree_still_loads(monkeypatch):
    monkeypatch.setattr(subprocess, "run", _boom)
    monkeypatch.setattr(reader_bridge, "_MOD", None)
    assert hasattr(reader_bridge.reader_module(), "fuse")
    assert hasattr(capture.capture_format(), "validate")


@pytest.mark.parametrize("mod", ["reader_bridge", "capture"])
def test_no_git_reference_in_the_source(mod):
    src = Path(importlib.import_module(f"ik_chess.perception.{mod}").__file__).read_text()
    assert "subprocess" not in src and "origin/" not in src
