"""Determinism (issue #167 gate 1): the same seed gives the identical commanded joint trace and result.
Two fresh interpreters with DIFFERENT PYTHONHASHSEED values (so set/dict ordering that depends on string hashes would show) play the same short game;
the SHA-256 of the whole commanded stream and the per-ply results must be identical. Needs MuJoCo (osmesa/egl), about 2 GB per process.
Run from the repo root: python -m pytest ik_chess/tests/test_determinism.py -q"""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _play(hashseed, extra=()):
    env = {**os.environ, "PYTHONHASHSEED": str(hashseed), "PYTHONPATH": ""}
    p = subprocess.run([sys.executable, "-m", "simtest.digest", *extra], cwd=ROOT, env=env, capture_output=True, text=True, timeout=1500)
    assert p.returncode == 0, p.stderr[-2000:]
    return json.loads(p.stdout.strip().splitlines()[-1])


def test_same_seed_same_trace_across_interpreters_and_hash_seeds():
    a, b = _play(0), _play(12345)
    assert a["ticks"] > 100 and all(p["ok"] for p in a["plies"]), a
    assert a["plies"] == b["plies"], (a["plies"], b["plies"])
    assert a["digest"] == b["digest"], f"the commanded stream differs between two runs of the same seed ({a['ticks']} vs {b['ticks']} ticks)"


def test_different_seed_gives_a_different_trace():
    """The digest must actually depend on the seed (the scatter), or the test above would pass vacuously."""
    assert _play(0, ["--seed", "5"])["digest"] != _play(0, ["--seed", "6"])["digest"]
