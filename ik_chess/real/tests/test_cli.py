import os
import subprocess
import sys
from pathlib import Path

import pytest

RUN = Path(__file__).resolve().parents[1] / "run.py"


def run(*a, input_=None):
    env = {**os.environ, "MUJOCO_GL": "osmesa"}
    return subprocess.run([sys.executable, str(RUN), *a], capture_output=True, text=True, input=input_, env=env, timeout=300)


def test_selfcheck_and_dry_run_plan_open_no_hardware(tmp_path):
    r = run("selfcheck", "--allow-nominal-board", "--config", str(tmp_path / "none.json"))
    assert "selfcheck OK" in r.stdout, r.stdout + r.stderr
    r = run("plan", "--allow-nominal-board", "--fen", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1",
            "--move", "e7e5", "--config", str(tmp_path / "none.json"))
    assert "robot move" in r.stdout and "mode=dry-run" in r.stdout, r.stdout + r.stderr


@pytest.mark.xfail(strict=True, reason="#172: stale, the repo now ships calib/board_model.json so the unmeasured-board refusal never triggers")
def test_execute_without_confirmation_does_not_move(tmp_path):
    r = run("move", "--execute", "--allow-nominal-board", "--fen", "8/8/8/8/8/8/8/8 w - - 0 1", "--move", "e7e5",
            "--config", str(tmp_path / "none.json"), input_="no\n")
    assert r.returncode != 0 and "not found" in (r.stdout + r.stderr)      # real modes refuse the unmeasured board


def test_confirmation_gate_with_a_real_board_file(tmp_path):
    from real.boardlayout import default_board_model
    bm = tmp_path / "board_model.json"
    default_board_model().save(bm)
    r = run("move", "--execute", "--board-model", str(bm), "--config", str(tmp_path / "none.json"),
            "--fen", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "--move", "e7e5", input_="no\n")
    assert r.returncode != 0 and "not confirmed" in (r.stdout + r.stderr) and "recording to" not in r.stdout
