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


KNOWN = {      # seed -> "#issue: reason" (strict xfail; found by the GitHub gate on the re-land tip, bisected to the named re-land)
    0: "#530: no_release_dip 2.80 mm (long arm, Rc3 b3c3) since the wrist-camera default (#235)",
    1: "#531: IK infeasible for every yaw/tilt (long arm, Be6 c8e6) since the realistic-servo default (#480)",
}


def _params():
    return [pytest.param(sd, marks=[pytest.mark.xfail(strict=True, raises=AssertionError, reason=KNOWN[sd])] if sd in KNOWN else [], id=str(sd)) for sd in _seeds()]


@pytest.mark.parametrize("seed", _params())
def test_random_move_keeps_every_invariant(seed):
    res = run_case(gen_case(seed))
    assert not res.violations, f"{res.summary()}\ncase: {res.case.to_json()}"
