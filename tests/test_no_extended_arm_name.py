"""The +50/+50 "extended" arm was removed on 2026-12-03 (user: "remove the extended arm from the whole repo, only keep the long arm").
Nothing that is tracked may use the arm's name any more, in a path or in text, except what docs/LEGACY_NAMES.md lists (frozen results, external ids, the upstream
design's own name, history) and the vendored upstream/ trees. The allowlist IS that table: every backticked token in its first column is both a path prefix/glob
and a string that exempts a line.
Other senses of the word ("extended lattice", "180 mm extended" for a spring, ...) do not match the arm-sense pattern below.
Also: the kit folder is hardware/so101_long_print."""
import fnmatch
import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
LEGACY = ROOT / "docs" / "LEGACY_NAMES.md"
OLD_KIT = "so101_extended_print"
# the arm sense: quoted ids, compounds, "extended arm" and friends
ARM_SENSE = re.compile(
    r"""extended[ _-]?(arm|so-?101|so101|6dof|follower|twin|links?\b|build|xj100|opening|oracle|nowrist|wrist|45|W\d|G\d|p100)"""
    r"""|so101_extended|["']extended["']|pi05[_-]extended|(?-i:\bEXTENDED\b)|\bextended/(long|stock|short)|stock/extended|apply_extended""", re.I)


def _git(*args):
    r = subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True)
    if r.returncode not in (0, 1):
        pytest.skip(f"not a git checkout: {r.stderr.strip()}")
    return r.stdout.splitlines()


def _tokens():
    toks = []
    for line in LEGACY.read_text().splitlines():
        if line.startswith("|") and not line.startswith("|--") and not line.startswith("| name"):
            toks += re.findall(r"`([^`]+)`", line.split("|")[1])
    return toks


def _path_ok(path, toks):
    return path.startswith("hardware/so101_long_print/upstream/") or any(
        path == t or path.startswith(t.rstrip("/") + "/") or fnmatch.fnmatch(path, t) for t in toks)


def test_the_legacy_table_exists_and_is_not_empty():
    assert LEGACY.is_file() and len(_tokens()) >= 8


def test_no_tracked_path_uses_the_old_names():
    toks = _tokens()
    bad = [p for p in _git("ls-files") if (OLD_KIT in p or "extended" in p.lower()) and not _path_ok(p, toks)]
    assert not bad, f"{len(bad)} tracked paths still say 'extended' and are not in docs/LEGACY_NAMES.md: {bad[:8]}"


def test_no_tracked_text_uses_the_arm_name_outside_the_legacy_table():
    toks = _tokens()
    bad = []
    for hit in _git("grep", "-I", "-n", "-i", "-E", "extended|" + OLD_KIT, "--", ".", ":!.beads", ":!tests/test_no_extended_arm_name.py"):
        path, _, rest = hit.split(":", 2)
        if _path_ok(path, toks) or any(t in rest for t in toks):
            continue
        if ARM_SENSE.search(rest) or OLD_KIT in rest:
            bad.append(f"{path}:{rest.strip()[:90]}")
    assert not bad, f"{len(bad)} lines use the removed arm's name outside docs/LEGACY_NAMES.md:\n" + "\n".join(bad[:25])


def test_the_long_kit_folder_exists():
    assert (ROOT / "hardware" / "so101_long_print" / "README.md").is_file()
