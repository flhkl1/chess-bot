"""Determinism (issue #167 gate 1): the same seed gives the identical commanded joint trace and result.
Two fresh interpreters with DIFFERENT PYTHONHASHSEED values (so set/dict ordering that depends on string hashes would show) play the same short game;
the SHA-256 of the whole commanded stream and the per-ply results must be identical. Needs MuJoCo (osmesa/egl), about 2 GB per process.
Run from the repo root: python -m pytest ik_chess/tests/test_determinism.py -q"""
import json
import os
import pytest
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _play(hashseed, extra=()):
    env = {**os.environ, "PYTHONHASHSEED": str(hashseed), "PYTHONPATH": ""}
    p = subprocess.run([sys.executable, "-m", "simtest.digest", *extra], cwd=ROOT, env=env, capture_output=True, text=True, timeout=1500)
    assert p.returncode == 0, p.stderr[-2000:]
    return json.loads(p.stdout.strip().splitlines()[-1])


def test_same_seed_same_trace_across_interpreters_and_hash_seeds(monkeypatch):
    # #261/#466: at the default spring's -7 deg floor the long arm cannot reach e2 on this layout (e2e4 fails in plan_grasp, then e7e5), and two identical failed runs are no determinism test. Pin the fixed spring
    # mount (-55 deg) like test_lift_soft_limit.py does; the digest game itself is unchanged.
    monkeypatch.setenv("IK_SPRING", "post")
    a, b = _play(0), _play(12345)
    assert a["ticks"] > 100 and all(p["ok"] for p in a["plies"]), a
    assert a["plies"] == b["plies"], (a["plies"], b["plies"])
    assert a["digest"] == b["digest"], f"the commanded stream differs between two runs of the same seed ({a['ticks']} vs {b['ticks']} ticks)"


def test_different_seed_gives_a_different_trace():
    """The digest must actually depend on the seed (the scatter), or the test above would pass vacuously."""
    assert _play(0, ["--seed", "5"])["digest"] != _play(0, ["--seed", "6"])["digest"]


import pytest  # noqa: E402

GAME = "e2e4,e7e5,g1f3,b8c6,f1c4,f8c5,e1g1,d7d6,f3e5,c6e5"      # a quiet opening with a castle (O-O) and a capture


@pytest.mark.skipif(not os.environ.get("SIMTESTS_HEAVY"), reason="a 10-ply game x 2 interpreters, about 10 min: the nightly heavy tier sets SIMTESTS_HEAVY=1")
def test_a_longer_game_with_a_castle_and_a_capture_is_bit_identical():
    a, b = _play(0, ["--moves", GAME, "--seed", "9"]), _play(777, ["--moves", GAME, "--seed", "9"])
    assert a["plies"] == b["plies"], (a["plies"], b["plies"])
    assert a["digest"] == b["digest"]
