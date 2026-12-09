"""#597: the EXECUTED path of a fast move must not touch a standing piece, with the goal clamp and the servo's lag in the loop.
ik_chess/real/exec_sim.py plans the move on the long rig's config (the real twin), runs it through the real Session / Replayer
against a clamped, frictional servo plant, and recomputes the twin's clearance at every tick of the planned rows and of the measured joints.
e7e5 (the pawn on e7 stands in front of the king on e8): planned +2.76 mm, executed -2.73 mm (switches off) / -3.25 mm (on) at the lift-off,
jaw against the king (12-08, before the slow lift-off). The plant's constants come from one rig number (g1), see the script: this is 'if the arm
behaves like that', not a rig measurement. Needs hardware/ (the long twin): ci-run extra_paths=hardware."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "piece_profiles_long.json").exists(), reason="needs the long rig's wooden-set profiles")


def _run(tmp_path, move, variant):
    out = tmp_path / f"{move}_{variant}.jsonl"
    r = subprocess.run([sys.executable, "-m", "real.exec_sim", "--workers", "1", "--only", move, "--variants", variant, "--out", str(out)],
                       cwd=ROOT / "ik_chess", capture_output=True, text=True, timeout=900)
    assert out.exists(), r.stdout[-1500:] + r.stderr[-1500:]
    rec = json.loads(out.read_text().splitlines()[0])
    assert "error" not in rec, rec["error"] + rec.get("tb", "")
    return rec


@pytest.mark.xfail(strict=True, reason="#597: the lift-off goes 3.3 mm into the king on e8 in the clamped-servo plant: a slow lift-off (setup.fast_lift_dps) does not help (the arm sticks at the "
                   "reversal, the same offset at any speed); the reversal preload / a clearance floor next to tall neighbours is the open fix")
@pytest.mark.parametrize("variant", ["on"])
def test_e7e5_executed_path_keeps_clear_of_the_king_on_e8(tmp_path, variant):
    rec = _run(tmp_path, "e7e5", variant)
    assert "refused" not in rec, rec.get("refused")
    c = rec["clearance_mm"]["nonflat"]
    assert c["planned_mm"] > 0.0, f"the PLANNED path touches something: {c}"
    assert c["executed_mm"] >= 0.0, (f"the EXECUTED path goes {c['executed_mm']} mm (planned {c['planned_mm']}) at the lift-off: "
                                      f"{rec['worst_executed_nonflat']}; peak lag {rec['peak_lag_deg']} deg")


@pytest.mark.xfail(strict=True, reason="#597: e1g1's rook leg: the wrist camera housing goes 3.7 mm into the king on g1 and the gripper 3.7 mm (planned +6.3 / +4.3 mm). The planner counts "
                   "the housing only inside 2 mm (HOUSING_VETO) with no margin; the clamp's lag eats the planned margin")
def test_e1g1_executed_path_keeps_the_camera_housing_and_the_gripper_clear_of_the_king():
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        rec = _run(Path(d), "e1g1", "on")
    assert "refused" not in rec, rec.get("refused")
    c = rec["clearance_mm"]
    assert c["housing"]["planned_mm"] > 0.0 and c["nonflat"]["planned_mm"] > 0.0, f"the PLANNED path touches something: {c}"
    assert c["housing"]["executed_mm"] >= 0.0 and c["nonflat"]["executed_mm"] >= 0.0, f"the EXECUTED path: {c}; peak lag {rec['peak_lag_deg']} deg"


@pytest.mark.xfail(strict=True, reason="#597: d1e2's PLANNED path holds -1.35 mm to the white king between the planner's skipped clearance checks (every-3rd-tick style advancement)")
def test_d1e2_planned_path_is_clear_at_every_tick():
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        rec = _run(Path(d), "d1e2", "on")
    if "refused" in rec:
        pytest.skip(f"refused: {rec['refused'][:200]}")
    c = rec["clearance_mm"]
    assert c["nonflat"]["planned_mm"] >= 0.0 and c["housing"]["planned_mm"] >= 0.0, f"the PLANNED path, scanned at every tick: {c}"


@pytest.mark.parametrize("move", ["e7e5", "d1e2"])
def test_floor_6mm_keeps_the_executed_path_clear(move, tmp_path):
    """#597: with the 6 mm planned-clearance floor (setup.fast_clearance_floor_mm), the planned AND executed paths of these moves stay >= 0 (arm, camera housing, carried piece)."""
    rec = _run(tmp_path, move, "onF6")
    assert "refused" not in rec, rec.get("refused")
    c = rec["clearance_mm"]
    for k in ("nonflat", "housing"):
        assert c[k]["planned_mm"] >= 6.0 - 0.01 or c[k]["planned_mm"] >= 0, c
        assert c[k]["executed_mm"] >= 0.0, f"{k}: {c}"


@pytest.mark.parametrize("move", ["e1g1", "d5d7"])
def test_floor_6mm_hands_unplannable_moves_to_the_slow_planner(move, tmp_path):
    """#597: at 6 mm these moves have no fast plan (refused, so the caller falls back to the slow planner) instead of a fast plan that goes negative when executed."""
    rec = _run(tmp_path, move, "onF6")
    assert "refused" in rec, rec
