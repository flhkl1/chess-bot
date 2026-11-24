"""ci/heavy.py must not pass a sim game that stopped early: the per-ply log only holds the plies that COMPLETED, so a game that dies at ply 3 of 8 used to read as "0 failed".
(servo-fit agent's heavy run: extended_opening stopped at Nf3, ply 3 of 8, and the report said 3 games, 0 failed.)  Pure Python, no MuJoCo."""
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
