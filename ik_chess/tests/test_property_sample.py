"""A small sample of the property harness (simtest/): randomized legal positions, scatter, piece sets and boards; invariants checked on the executed stream
(joint limits, no collision, clearance gate, no release dip, bystanders undisturbed). The sample is fixed by seed so CI is reproducible; a failure prints the
case JSON, which `Case.from_json` replays. More seeds: SIMTEST_SEEDS=0-40 python -m pytest ik_chess/tests/test_property_sample.py -q (heavy: run through dibs)."""
import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import gen_case, run_case  # noqa: E402


def _seeds():
    s = os.environ.get("SIMTEST_SEEDS", "0-1")
    a, _, b = s.partition("-")
    return list(range(int(a), int(b or a) + 1))


@pytest.mark.parametrize("seed", _seeds())
def test_random_move_keeps_every_invariant(seed):
    res = run_case(gen_case(seed))
    assert not res.violations, f"{res.summary()}\ncase: {res.case.to_json()}"
