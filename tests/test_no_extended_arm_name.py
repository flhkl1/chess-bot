"""The long-arm print kit lives in hardware/so101_long_print (user request 2026-12-03: "remove the extended arm from the repo, keep the long arm").
Phase 1 scope: the old folder name must not come back, as a tracked path or as a reference in any tracked text file.
Allowed: .beads (the tracker's history) and this file. The arm id "extended" (the +50/+50 preset), src/policy/extended and results/ wait for the user's decision."""
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
OLD = "so101_extended_print"
ALLOW = (".beads/", "tests/test_no_extended_arm_name.py")


def _git(*args):
    r = subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True)
    if r.returncode not in (0, 1):
        pytest.skip(f"not a git checkout: {r.stderr.strip()}")
    return r.stdout.splitlines()


def test_no_tracked_path_uses_the_old_kit_folder_name():
    bad = [p for p in _git("ls-files") if OLD in p]
    assert not bad, f"{len(bad)} tracked paths still say {OLD}: {bad[:5]}"


def test_no_tracked_text_refers_to_the_old_kit_folder_name():
    hits = [h for h in _git("grep", "-I", "-l", OLD, "--", ".", *(f":!{a}" for a in ALLOW))]
    assert not hits, f"files still mention {OLD}: {hits[:10]}"


def test_the_long_kit_folder_exists():
    assert (ROOT / "hardware" / "so101_long_print" / "README.md").is_file()
