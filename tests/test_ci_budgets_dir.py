"""#418: one budget file per test (ci/budgets/) next to the legacy ci/mem_budget.json, and union merges for the two line lists, so two PRs that each add a test no longer conflict.
Pure Python plus git in a temp repo; no simulation."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ci"))
import heavy  # noqa: E402


def test_the_directory_wins_over_the_legacy_file(tmp_path, monkeypatch):
    (tmp_path / "ci" / "budgets").mkdir(parents=True)
    (tmp_path / "ci" / "mem_budget.json").write_text(json.dumps({"a/test_x.py": {"mem": "1G", "est": "5m"}, "a/test_y.py": {"mem": "2G", "est": "6m"}}))
    (tmp_path / "ci" / "budgets" / "a__test_x.json").write_text(json.dumps({"file": "a/test_x.py", "mem": "3G", "est": "9m"}))
    (tmp_path / "ci" / "budgets" / "a__test_z.json").write_text(json.dumps({"file": "a/test_z.py", "mem": "4G", "est": "1m"}))
    monkeypatch.setattr(heavy, "ROOT", tmp_path)
    assert heavy.budget() == {"a/test_x.py": {"mem": "3G", "est": "9m"}, "a/test_y.py": {"mem": "2G", "est": "6m"}, "a/test_z.py": {"mem": "4G", "est": "1m"}}


def test_without_the_directory_the_legacy_file_is_read_as_before(tmp_path, monkeypatch):
    (tmp_path / "ci").mkdir()
    (tmp_path / "ci" / "mem_budget.json").write_text(json.dumps({"a/test_y.py": {"mem": "2G", "est": "6m"}}))
    monkeypatch.setattr(heavy, "ROOT", tmp_path)
    assert heavy.budget() == {"a/test_y.py": {"mem": "2G", "est": "6m"}}


def test_every_budget_file_is_well_formed_names_an_existing_test_and_is_not_also_in_the_legacy_file():
    legacy = json.loads((ROOT / "ci" / "mem_budget.json").read_text())
    files = sorted((ROOT / "ci" / "budgets").glob("*.json"))
    assert files, "the directory must hold at least this test's own budget"
    bad = []
    for f in files:
        e = json.loads(f.read_text())
        if set(e) != {"file", "mem", "est"}:
            bad.append(f"{f.name}: keys {sorted(e)} (want file, mem, est)")
            continue
        if f.name != e["file"].replace("/", "__")[:-3] + ".json":
            bad.append(f"{f.name}: file name does not match its 'file' {e['file']}")
        if not (ROOT / e["file"]).exists():
            bad.append(f"{f.name}: {e['file']} does not exist")
        if e["file"] in legacy:
            bad.append(f"{f.name}: {e['file']} is also in ci/mem_budget.json (migrate it, do not keep both)")
        heavy.minutes(e["est"])          # raises on a bad estimate
    assert bad == [], bad


def test_gitattributes_declares_union_for_the_two_line_lists():
    # the staged/committed copy: the local CI's sparse checkout has no root dotfiles in the working tree
    attrs = subprocess.run(["git", "show", ":.gitattributes"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.splitlines()
    assert "ci/fast_tests.txt merge=union" in attrs and "ci/test_tiers.txt merge=union" in attrs


def test_a_union_merge_keeps_the_lines_both_sides_added(tmp_path):
    def git(*a, check=True):
        return subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", "-c", "init.defaultBranch=main", *a], cwd=tmp_path, capture_output=True, text=True, check=check)
    git("init", "-q")
    (tmp_path / ".gitattributes").write_text("ci_list.txt merge=union\n")
    (tmp_path / "ci_list.txt").write_text("tests/test_a.py   # 1\n")
    git("add", "-A"); git("commit", "-qm", "base")
    git("checkout", "-qb", "left"); (tmp_path / "ci_list.txt").write_text("tests/test_a.py   # 1\ntests/test_left.py   # 2\n"); git("commit", "-qam", "left")
    git("checkout", "-q", "main"); git("checkout", "-qb", "right"); (tmp_path / "ci_list.txt").write_text("tests/test_a.py   # 1\ntests/test_right.py   # 3\n"); git("commit", "-qam", "right")
    r = git("merge", "--no-edit", "left", check=False)
    assert r.returncode == 0, r.stdout + r.stderr
    lines = (tmp_path / "ci_list.txt").read_text().splitlines()
    assert sorted(l.split()[0] for l in lines) == ["tests/test_a.py", "tests/test_left.py", "tests/test_right.py"]
