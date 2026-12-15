"""ci/heavy.py must not pass a sim game that stopped early: the per-ply log only holds the plies that COMPLETED, so a game that dies at ply 3 of 8 used to read as "0 failed".
(servo-fit agent's heavy run: a 50 mm-arm opening game stopped at Nf3, ply 3 of 8, and the report said 3 games, 0 failed.)  Pure Python, no MuJoCo."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ci"))
import heavy  # noqa: E402


def _job(tmp_path, plies, max_plies=8, write=True):
    res = tmp_path / "g_log.json"
    if write:
        res.write_text(json.dumps(dict(args={}, plies=[dict(uci=f"m{i}", ok=True) for i in range(plies)])))
    return dict(kind="game", name="g", result=str(res), log=str(tmp_path / "g.log"), expected=str(max_plies))


def test_a_game_that_stopped_early_fails(tmp_path):
    row = heavy._game_row(_job(tmp_path, plies=3, max_plies=8))
    assert not row["ok"], row
    assert "3" in row["note"] and "8" in row["note"], row


def test_a_complete_game_passes(tmp_path):
    assert heavy._game_row(_job(tmp_path, plies=8, max_plies=8))["ok"]


def test_a_missing_log_fails(tmp_path):
    assert not heavy._game_row(_job(tmp_path, plies=0, write=False))["ok"]


def test_an_empty_log_fails(tmp_path):
    assert not heavy._game_row(_job(tmp_path, plies=0))["ok"]


def test_a_failed_ply_still_fails(tmp_path):
    j = _job(tmp_path, plies=8)
    d = json.loads(Path(j["result"]).read_text())
    d["plies"][4]["ok"] = False
    Path(j["result"]).write_text(json.dumps(d))
    assert not heavy._game_row(j)["ok"]


def test_expected_plies_is_max_plies_capped_by_the_pgn():
    pgn = ROOT / "ik_chess" / "games" / "castle_kingside.pgn"
    assert heavy.expected_plies(pgn, ["--max-plies", "4"]) == 4
    assert heavy.expected_plies(pgn, ["--max-plies", "9999"]) <= 9999
    assert heavy.expected_plies(pgn, ["--max-plies", "9999"]) > 4


def test_every_heavy_file_has_a_budget_and_a_timeout_that_follows_its_estimate():
    """#208: test_known_failures hit the flat 3000 s per-file timeout (14 tests, one still running) because it had no budget entry (default est 10m). Every test file must be in
    ci/mem_budget.json, and the kill timeout must be at least twice its dibs estimate."""
    files = sorted(str(p.relative_to(ROOT)) for d in heavy.DIRS for p in (ROOT / d).glob("test_*.py"))
    bud = heavy.budget()
    assert [f for f in files if f not in bud] == []
    for f in files:
        est_s = heavy.minutes(bud[f]["est"]) * 60
        assert heavy.file_timeout(f) >= 2 * est_s, f
    assert heavy.file_timeout("ik_chess/real/tests/test_known_failures.py") > 3000


def test_a_file_that_skips_fails_unless_it_is_on_the_allowlist():
    """#382: a gate that read only the exit code counted '10 passed, 2 skipped' (test_rail_hop_clearance, sparse checkout without hardware/) as green."""
    rows = [dict(file="a.py", rc=0, skipped=2), dict(file="b.py", rc=0, skipped=0), dict(file="c.py", rc=0), dict(file="d.py", rc=0, skipped=1)]
    assert heavy.unexpected_skips(rows, {"d.py"}) == ["a.py"]
    assert heavy.unexpected_skips(rows, set()) == ["a.py", "d.py"]


def test_the_rail_layout_files_are_never_on_the_skip_allowlist_and_raise_instead_of_skipping():
    allowed = heavy.allowed_skips()
    for f in ("ik_chess/tests/test_rail_hop_clearance.py", "ik_chess/tests/test_retreat_keeps_released_piece.py"):
        assert f not in allowed, f
        src = (ROOT / f).read_text()
        assert "skipif" not in src and "raise RuntimeError" in src and "layout_Bwood_lean.json" in src, f


def test_every_allowlisted_file_exists():
    assert [f for f in heavy.allowed_skips() if not (ROOT / f).exists()] == []
