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


def _canon(plies):
    """The plies as text: json writes a failed ply's err_mm NaN as the word NaN, so two identical records compare equal (list == list does not: NaN != NaN, #473)."""
    return [json.dumps(p, sort_keys=True) for p in plies]


def _failed(rec):
    return [f"{p.get('uci')} failed in phase {p.get('phase')}" for p in rec["plies"] if not p["ok"]]


def _check_identical(a, b):
    """Bit-identity only (#562): two runs of the same seed give the same per-ply records and the same commanded stream. A failed ply that fails the same way in both is NOT nondeterminism, so it is not judged here:
    test_the_digest_game_plans_every_ply says it, by itself (#473, #562)."""
    assert _canon(a["plies"]) == _canon(b["plies"]), (a["plies"], b["plies"])
    assert a["digest"] == b["digest"], f"the commanded stream differs between two runs of the same seed ({a['ticks']} vs {b['ticks']} ticks)"


def test_ply_comparison_treats_identical_failed_plies_as_equal():
    """#473: the old `a["plies"] == b["plies"]` called two identical traces holding a failed ply (err_mm NaN) 'not bit-identical'. #562: the determinism test no longer judges whether plies succeed."""
    a, b = (dict(plies=[dict(uci="e7e5", ok=False, phase="grasp", err_mm=float("nan"), sim_s=1.25)], digest="x", ticks=200) for _ in range(2))      # two DISTINCT NaN objects (json.loads happens to hand out one shared NaN, which hides the problem; a NaN from arithmetic would not)
    assert a["plies"] != b["plies"]                       # the old comparison: wrongly "different"
    _check_identical(a, b)                                # the new one: equal
    good = dict(plies=[dict(uci="e7e5", ok=True, phase="done", err_mm=1.5, sim_s=1.25)], digest="x", ticks=200)
    _check_identical(good, dict(good, plies=[dict(good["plies"][0])]))
    with pytest.raises(AssertionError):                # a real difference is still caught
        _check_identical(good, dict(good, plies=[dict(good["plies"][0], err_mm=1.500001)]))
    with pytest.raises(AssertionError):
        _check_identical(good, dict(good, digest="y"))


@pytest.fixture(scope="module")
def digest_pair():
    """The digest game played in two fresh interpreters with different hash seeds, once for the tests below (each is about 3 min)."""
    return _play(0), _play(12345)


def test_same_seed_same_trace_across_interpreters_and_hash_seeds(digest_pair):
    a, b = digest_pair
    assert a["ticks"] > 100, a
    _check_identical(a, b)


@pytest.mark.xfail(strict=True, raises=AssertionError, reason="#466 and #562: long arm at the current spring's -7 deg floor the digest game's e2e4 fails in plan_grasp (IK infeasible for every yaw/tilt, #466); e7e5 fails in grasp (err_mm NaN) under the realistic servo (#562, its own cause, not #466). Main's heavy 48149961063: e2e4 plan_grasp, e7e5 grasp")
def test_the_digest_game_plans_every_ply(digest_pair):
    a, b = digest_pair
    assert not _failed(a) and not _failed(b), f"a ply FAILED (this is not nondeterminism): run a {_failed(a)}, run b {_failed(b)}"


def test_different_seed_gives_a_different_trace():
    """The digest must actually depend on the seed (the scatter), or the test above would pass vacuously."""
    assert _play(0, ["--seed", "5"])["digest"] != _play(0, ["--seed", "6"])["digest"]


import pytest  # noqa: E402

GAME = "e2e4,e7e5,g1f3,b8c6,f1c4,f8c5,e1g1,d7d6,f3e5,c6e5"      # a quiet opening with a castle (O-O) and a capture


HEAVY_ONLY = pytest.mark.skipif(not os.environ.get("SIMTESTS_HEAVY"), reason="a 10-ply game x 2 interpreters, about 10 min: the nightly heavy tier sets SIMTESTS_HEAVY=1")


@pytest.fixture(scope="module")
def longer_pair():
    """The longer game played once in two fresh interpreters (hash seeds 0 and 777), for the two tests below."""
    a, b = _play(0, ["--moves", GAME, "--seed", "9"]), _play(777, ["--moves", GAME, "--seed", "9"])
    print("LONGGAME failed plies:", _failed(a), _failed(b), "plies:", [(p.get("uci"), p.get("ok"), p.get("phase")) for p in a["plies"]])
    return a, b


@HEAVY_ONLY
def test_a_longer_game_with_a_castle_and_a_capture_is_bit_identical(longer_pair):
    _check_identical(*longer_pair)


@HEAVY_ONLY
@pytest.mark.xfail(strict=True, raises=AssertionError, reason="#466 and #562: all 10 plies fail in both interpreters (ci-run 48194097247 at 964cf8c0): e2e4, g1f3, f1c4, e1g1 in plan_grasp (the spring floor, #466: the same IK-infeasible class as the KNOWN matrix cells); e7e5 in grasp under the realistic servo (#562's second cause); b8c6, f8c5, d7d6 in travel_to_pick and f3e5, c6e5 in verify_source, which follow the failed plies before them (inferred, not separately diagnosed). Not a nondeterminism: identical in both runs")
def test_the_longer_game_plans_every_ply(longer_pair):
    a, b = longer_pair
    assert not _failed(a) and not _failed(b), f"a ply FAILED (this is not nondeterminism, #473): run a {_failed(a)}, run b {_failed(b)}"
