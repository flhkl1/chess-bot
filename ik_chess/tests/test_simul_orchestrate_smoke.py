"""Smoke of the simul orchestration entry point: ONE board, ONE move, stand-in localiser at 1.2 mm, no engine. Catches wiring clashes (the first M4 run died on a name clash in every move) in one minute instead of a queue cycle.
Run through dibs (a world is about 1 GB): python -m pytest tests/test_simul_orchestrate_smoke.py -q   (PYTHONPATH=scripts for the layout helpers)"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import simul_orchestrate as so  # noqa: E402


def test_one_board_one_move_runs_end_to_end(tmp_path):
    out = tmp_path / "o.json"
    so.main([str(out), "--boards", "0", "--rounds", "1", "--sigma-mm", "1.2", "--seed", "1", "--engine", "first"])
    d = json.loads(out.read_text())
    row = d["rows"][0]
    assert row["phase"] != "exception", row["why"]
    assert row["ok"], row                                     # the move was played and the board matches the chess state
    assert row["loop_converged"] and row["loop_moves"] >= 1   # the carriage went to the station through the closed loop
    assert row["clamped"] is True                             # board 0 station (-170 mm) is below the legal travel: clamped to the end stop
