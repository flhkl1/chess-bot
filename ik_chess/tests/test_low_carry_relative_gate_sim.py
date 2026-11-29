"""#299: the real planner and simulator on the two stock-arm plies that regressed with the low carry (tour_k, seed 1, stock arm, team27 board): ply 3 Nb5 (the low carry kept 4.97 mm to b_P_7 where the
normal carry kept 7.66 mm) and ply 4 c6 (1.62 mm to w_N_1 against 2.78 mm, a new release lift dip and a lost pawn).

Each ply is played from the SAME start state as the carry-off run: the carry is OFF for every earlier ply (bit-identical to the baseline, which the comparison also checks) and ON for that ply only
(scorecard.py --low-carry-at N). The gate is the per-ply comparison against the carry-off baseline: no new violation, no lower minimum clearance, no new failure. No tolerance.
Run from ik_chess/: python -m pytest tests/test_low_carry_relative_gate_sim.py -q   (scorecard runs: about 40 minutes; run through dibs, 3 GB)"""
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


XF = "#299: low carry is not yet clearance-neutral from the same start state ({}); the feature is not fixed, so the gate stays red here (strict xfail: it must start failing the day it is fixed)"


@pytest.mark.parametrize("n", [pytest.param(3, marks=pytest.mark.xfail(strict=True, reason=XF.format("stock Nb5: 7.62 against 7.63 mm to b_P_7"))),
                               pytest.param(4, marks=pytest.mark.xfail(strict=True, reason=XF.format("stock c6: carry-off fails at the grasp (#217), low carry gets further")))])
def test_low_carry_on_one_ply_never_does_worse_than_the_carry_off_run_from_the_same_start_state(off, tmp_path, n):
    import scorecard as S
    on = run(tmp_path / f"on{n}", "--low-carry-at", str(n), plies=n)
    bad, skipped = S.compare_to_baseline(S.load_rows(on), S.load_rows(off))
    assert not skipped, skipped
    assert not bad, "\n".join(bad)


@pytest.mark.parametrize("arm,board", [("stock", "team27"), ("long", "b57")])
def test_e2_e4_takes_the_low_carry_on_both_arms(tmp_path, arm, board):
    """The feature's showcase: a clear path, a pawn pushed forward. With the low carry on the piece is carried at about 35 mm TCP height, off about 102 mm. A change that silently turns the low carry off (a flag, the
    never-closer rule refusing every tie) fails this. (The first pawn grasp of this position still fails on pawn heights, #217, with the carry on or off: the carry height is measured regardless.)"""
    import json
    def held_tcp(extra, name):
        out = tmp_path / name
        r = subprocess.run([sys.executable, str(SC), "--arm", arm, "--board", board, "--game", "push", "--seed", "1", "--out", str(out), *extra], env=ENV, cwd=str(HERE.parent), capture_output=True, text=True, timeout=3000)
        assert r.returncode == 0, r.stderr[-2000:]
        rows = [json.loads(x) for x in (out / "rows.jsonl").read_text().splitlines() if x]
        return [x for x in rows if x.get("ply", -1) > 0][0]["max_held_tcp_mm"]
    on, off = held_tcp(["--low-carry"], "on"), held_tcp([], "off")
    assert off > 90.0 and on < 60.0, f"held TCP max: low carry on {on} mm, off {off} mm"


@pytest.mark.parametrize("arm,board", [("stock", "team27")])    # the long arm: test_carry_default.py (the scorecard long arm loses g8 at the grasp with the carry on or off, so it never carries)
def test_g8_f6_from_the_start_uses_the_normal_carry_on_both_arms(tmp_path, arm, board):
    """The user's rule (#299): the low carry is not for risky moves such as a knight coming out from behind its pawns. With the low carry switched on, g8-f6 from the start is carried exactly as with it off:
    the same held TCP height (high, above 90 mm) and the same minimum clearances to the last digit."""
    import json
    def row(extra, name):
        out = tmp_path / name
        r = subprocess.run([sys.executable, str(SC), "--arm", arm, "--board", board, "--game", "knight_out", "--seed", "1", "--out", str(out), *extra], env=ENV, cwd=str(HERE.parent), capture_output=True, text=True, timeout=3000)
        assert r.returncode == 0, r.stderr[-2000:]
        return [x for x in (json.loads(y) for y in (out / "rows.jsonl").read_text().splitlines() if y) if x.get("ply", -1) > 0][0]
    on, off = row(["--low-carry"], "on"), row([], "off")
    assert off["max_held_tcp_mm"] > 90.0, off["max_held_tcp_mm"]
    assert on["max_held_tcp_mm"] == off["max_held_tcp_mm"] and on["min_clear_mm"] == off["min_clear_mm"] and on["outcome"] == off["outcome"], (on["max_held_tcp_mm"], off["max_held_tcp_mm"], on["min_clear_mm"], off["min_clear_mm"])
