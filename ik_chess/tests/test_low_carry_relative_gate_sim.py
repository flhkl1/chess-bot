"""#299: the real planner and simulator on the two stock-arm plies that regressed with the low carry (tour_k, seed 1, stock arm, team27 board): ply 3 Nb5 (the low carry kept 4.97 mm to b_P_7 where the
normal carry kept 7.66 mm) and ply 4 c6 (1.62 mm to w_N_1 against 2.78 mm, a new release lift dip and a lost pawn).

Each ply is played from the SAME start state as the carry-off run: the carry is OFF for every earlier ply (bit-identical to the baseline, which the comparison also checks) and ON for that ply only
(scorecard.py --low-carry-at N). The gate is the per-ply comparison against the carry-off baseline: no new violation, no lower minimum clearance, no new failure. No tolerance.
Run from ik_chess/: python -m pytest tests/test_low_carry_relative_gate_sim.py -q   (three scorecard runs of 4, 3 and 4 plies: about 25 minutes; run through dibs, 3 GB)"""
import os
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
SC = HERE / "scripts" / "scorecard.py"
sys.path.insert(0, str(HERE / "scripts"))
ENV = dict({k: v for k, v in os.environ.items() if not k.startswith("IK_")}, PYTHONPATH="", MUJOCO_GL="osmesa")        # the scorecard refuses to run with an IK_* variable set


def run(out, *extra, plies):
    r = subprocess.run([sys.executable, str(SC), "--arm", "stock", "--board", "team27", "--game", "tour_k", "--seed", "1", "--max-plies", str(plies), "--out", str(out), *extra],
                       env=ENV, cwd=str(HERE.parent), capture_output=True, text=True, timeout=3000)
    assert r.returncode == 0, r.stderr[-2000:]
    return out


@pytest.fixture(scope="module")
def off(tmp_path_factory):
    return run(tmp_path_factory.mktemp("carry_off"), plies=4)


@pytest.mark.parametrize("n", [3, 4])
def test_low_carry_on_one_ply_never_does_worse_than_the_carry_off_run_from_the_same_start_state(off, tmp_path, n):
    import scorecard as S
    on = run(tmp_path / f"on{n}", "--low-carry-at", str(n), plies=n)
    bad, skipped = S.compare_to_baseline(S.load_rows(on), S.load_rows(off))
    assert not skipped, skipped
    assert not bad, "\n".join(bad)
