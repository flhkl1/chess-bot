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


def _check_plies(a, b):
    """A failed ply is a FAILURE, said first and by itself; only a clean pair is then compared for bit-identity (#473)."""
    assert not _failed(a) and not _failed(b), f"a ply FAILED (this is not nondeterminism): run a {_failed(a)}, run b {_failed(b)}"
    assert _canon(a["plies"]) == _canon(b["plies"]), (a["plies"], b["plies"])


def _xfail_if_failed_identically(a, b):
    """#562: a game that cannot be played (plies FAIL, identically in both interpreters, same digest) says nothing about nondeterminism, so it is an expected failure tracked there, not a red job. ANY difference between the two
    runs (a ply record, the digest) is NOT excused: it falls through to _check_plies, which fails."""
    if (_failed(a) or _failed(b)) and _canon(a["plies"]) == _canon(b["plies"]) and a.get("digest") == b.get("digest"):
        pytest.xfail(f"#562: {len(_failed(a))} of {len(a['plies'])} plies failed identically in both runs (first: {_failed(a)[0]}); the game is not playable yet")


def _rec(oks, digest="d1", err=1.5):
    return dict(digest=digest, ticks=200, plies=[dict(uci=f"m{i}", ok=ok, phase="done" if ok else "grasp", err_mm=err if ok else float("nan"), sim_s=1.0) for i, ok in enumerate(oks)])


def test_identically_failed_game_is_an_expected_failure_but_any_difference_stays_red():
    """The follow-up of #473: the heavy determinism job must stop being red for a reason tracked in #562, and stay able to catch real nondeterminism."""
    with pytest.raises(pytest.xfail.Exception, match="#562"):
        _xfail_if_failed_identically(_rec([True, False]), _rec([True, False]))
    for a, b in [(_rec([True, False]), _rec([False, False])),                        # a different set of failed plies
                 (_rec([True, False]), _rec([True, False], digest="d2")),             # same plies, different commanded stream
                 (_rec([True, False]), _rec([True, True]))]:                          # one run played it, the other did not
        _xfail_if_failed_identically(a, b)                                            # no xfail for a real difference ...
        with pytest.raises(AssertionError):
            _check_plies(a, b)                                                        # ... it fails red
    _xfail_if_failed_identically(_rec([True, True]), _rec([True, True]))              # a clean game is never excused
    _check_plies(_rec([True, True]), _rec([True, True]))
    with pytest.raises(AssertionError) as e:                                          # a clean pair that differs fails with a difference, not as "a ply FAILED"
        _check_plies(_rec([True, True]), _rec([True, True], err=1.500001))
    assert "FAILED" not in str(e.value)


def test_ply_comparison_treats_identical_failed_plies_as_equal_but_as_failures():
    """#473: the old `a["plies"] == b["plies"]` called two identical traces holding a failed ply (err_mm NaN) 'not bit-identical'."""
    a, b = (dict(plies=[dict(uci="e7e5", ok=False, phase="grasp", err_mm=float("nan"), sim_s=1.25)]) for _ in range(2))      # two DISTINCT NaN objects (json.loads happens to hand out one shared NaN, which hides the problem; a NaN from arithmetic does not)
    assert a["plies"] != b["plies"]                       # the old comparison: wrongly "different"
    assert _canon(a["plies"]) == _canon(b["plies"])       # the new one: equal
    with pytest.raises(AssertionError, match="FAILED"):
        _check_plies(a, b)
    good = dict(plies=[dict(uci="e7e5", ok=True, phase="done", err_mm=1.5, sim_s=1.25)])
    _check_plies(good, dict(plies=[dict(good["plies"][0])]))
    with pytest.raises(AssertionError) as e:           # a real difference is still caught, and is not mislabelled a failure
        _check_plies(good, dict(plies=[dict(good["plies"][0], err_mm=1.500001)]))
    assert "FAILED" not in str(e.value)


def test_same_seed_same_trace_across_interpreters_and_hash_seeds():
    a, b = _play(0), _play(12345)
    _check_plies(a, b)
    assert a["ticks"] > 100, a
    assert a["digest"] == b["digest"], f"the commanded stream differs between two runs of the same seed ({a['ticks']} vs {b['ticks']} ticks)"


def test_different_seed_gives_a_different_trace():
    """The digest must actually depend on the seed (the scatter), or the test above would pass vacuously."""
    assert _play(0, ["--seed", "5"])["digest"] != _play(0, ["--seed", "6"])["digest"]


import pytest  # noqa: E402

GAME = "e2e4,e7e5,g1f3,b8c6,f1c4,f8c5,e1g1,d7d6,f3e5,c6e5"      # a quiet opening with a castle (O-O) and a capture


@pytest.mark.skipif(not os.environ.get("SIMTESTS_HEAVY"), reason="a 10-ply game x 2 interpreters, about 10 min: the nightly heavy tier sets SIMTESTS_HEAVY=1")
def test_a_longer_game_with_a_castle_and_a_capture_is_bit_identical():
    a, b = _play(0, ["--moves", GAME, "--seed", "9"]), _play(777, ["--moves", GAME, "--seed", "9"])
    _xfail_if_failed_identically(a, b)
    _check_plies(a, b)
    assert a["digest"] == b["digest"]
