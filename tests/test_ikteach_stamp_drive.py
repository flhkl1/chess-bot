"""cb-5jmx: importing src/ikteach/stamp_drive.py must never touch Drive (it used to re-stamp 9 dataset parts when an import check loaded it).
rclone is mocked: the module may only call it from main()."""
import importlib
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "ikteach"))


class FakeRclone:
    """Records every command; `lsf` lists one part, `copyto` copies a canned ply_labels.json down and records uploads."""

    def __init__(self, tmp):
        self.calls, self.uploads, self.tmp = [], {}, tmp

    def __call__(self, cmd, **kw):
        self.calls.append(cmd)
        r = subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")
        if "lsf" in cmd:
            r.stdout = "part_a/\n"
        elif "copyto" in cmd:
            src, dst = cmd[-2], cmd[-1]
            if src.startswith("Pathfinder:"):
                Path(dst).write_text(json.dumps({"ik_pin_commit": "abc", "episodes": {"0": {}}, "games": {"g": {}}}))
            else:
                self.uploads[Path(src).name] = json.loads(Path(src).read_text())
        return r


def _fresh_import():
    sys.modules.pop("stamp_drive", None)
    return importlib.import_module("stamp_drive")


def test_importing_the_module_runs_no_command_and_parses_no_arguments(monkeypatch):
    fake = FakeRclone(None)
    monkeypatch.setattr(subprocess, "run", fake)
    monkeypatch.setattr(sys, "argv", ["pytest", "--not-an-option-of-stamp-drive"])    # argparse at import would SystemExit
    mod = _fresh_import()
    assert fake.calls == [] and callable(mod.main)


def test_main_stamps_jaw_mu_on_every_part(monkeypatch, tmp_path):
    fake = FakeRclone(tmp_path)
    monkeypatch.setattr(subprocess, "run", fake)
    monkeypatch.setenv("HOME", str(tmp_path))
    mod = _fresh_import()
    mod.main(["--mu", "3.5", "--dest", "x/y"])
    assert fake.uploads["ply_labels.json"]["jaw_mu"] == 3.5 and fake.uploads["ply_labels.json"]["episodes"]["0"]["jaw_mu"] == 3.5
    assert fake.uploads["provenance.json"]["jaw_mu"] == [3.5]
    assert sum("lsf" in c for c in fake.calls) == 1
