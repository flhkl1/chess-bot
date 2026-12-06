"""The structural analysis reads the print kit from the working tree only. It used to fall back to `git show origin/print-kit-fixes|split|springs`
(branches that are deleted or archived), which turns a missing file into a git failure or, worse, a stale file from a dead branch.
A missing kit file must fail loudly with FileNotFoundError and never shell out to git."""
import ast
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "robot" / "analysis" / "structural"))
import common  # noqa: E402


def _boom(*a, **k):
    raise AssertionError(f"structural/common.py shelled out: {a}")


def test_a_missing_kit_file_fails_loudly_without_shelling_out(monkeypatch, tmp_path):
    monkeypatch.setattr(subprocess, "run", _boom)
    monkeypatch.setattr(common, "KIT", tmp_path / "empty_kit")
    monkeypatch.setattr(common, "SCRATCH", tmp_path / "scratch")
    with pytest.raises(FileNotFoundError):
        common._kit_file("stl/long_arm/Upper_arm_SO101_plus150_spring.stl")


def test_a_present_kit_file_is_returned_without_shelling_out(monkeypatch, tmp_path):
    kit = tmp_path / "kit"
    (kit / "stl").mkdir(parents=True)
    (kit / "stl" / "x.stl").write_bytes(b"solid")
    monkeypatch.setattr(subprocess, "run", _boom)
    monkeypatch.setattr(common, "KIT", kit)
    assert common._kit_file("stl/x.stl") == kit / "stl" / "x.stl"


def test_every_kit_file_the_analysis_needs_is_in_the_tree():
    """Files _kit_file() is asked for by the structural code (the +150 spring ear plate is legacy: the final upper link is +140, and it fails loudly if asked for)."""
    kit = ROOT / "hardware" / "so101_extended_print"
    for rel in ("stl/springs/Rotation_Pitch_SO101_springpost.stl", "stl/split/assembled/Under_arm_SO101_plus150_assembled_split.stl", "stl/long_arm/Under_arm_SO101_plus150.stl",
                "stl/long_arm/Upper_arm_SO101_plus140_spring.stl", "stl/split/assembled/Upper_arm_SO101_plus140_spring_assembled_split.stl"):
        assert (kit / rel).exists(), rel


def test_the_module_has_no_git_or_subprocess_code():
    src = (ROOT / "src" / "robot" / "analysis" / "structural" / "common.py").read_text()
    tree = ast.parse(src)
    names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    assert "subprocess" not in names
    assert "origin/print-kit" not in src
