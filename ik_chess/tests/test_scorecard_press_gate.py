"""#358 (user decision 2026-12-01): the scorecard's 5 mm / contact gate ignores ONLY the geom(s) of the clock button the arm is pressing, and ONLY inside the press window (Skills.press sets `press_who`
and clears it, also on an exception). The rest of the clock (the body, the other button) and every piece keep the gate, during the press too.

Part 1: the exemption and the window on stubs (no simulator). Part 2: the real simulator, long arm, Na3 on the b57 board: the gripper is 3.4 mm from the clock BODY (not the button) at the press, and that
is still a neighbour_clearance violation (the exemption does not reach the body).
Run from ik_chess/: python -m pytest tests/test_scorecard_press_gate.py -q   (part 2 builds a world: 1.5 GB, run through dibs)"""
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / "scripts"))
sys.path.insert(0, str(HERE))
import scorecard as S  # noqa: E402


def test_only_the_pressed_button_is_exempt():
    assert S.button_exempt("btn_w", "w") and S.button_exempt("btn_b", "b")
    assert not S.button_exempt("btn_b", "w") and not S.button_exempt("btn_w", "b"), "the OTHER button keeps the gate"
    assert not S.button_exempt("clock", "w") and not S.button_exempt("clock", "b"), "the clock body keeps the gate during the press"
    assert not S.button_exempt("w_P_3", "w") and not S.button_exempt("board", "b"), "no piece, no board"


def test_outside_the_press_segment_nothing_is_exempt():
    for who in (None, "", "x"):
        assert not any(S.button_exempt(b, who) for b in ("btn_w", "btn_b", "clock"))
    assert S.button_exempt("btn_w", "w", "press") and S.button_exempt("btn_w", "w", "retreat") and not S.button_exempt("btn_w", "w", "carry") and not S.button_exempt("btn_w", "w", "approach"), "the segment is the press and the retreat merged into it"
    assert not S.button_exempt("btn_w", "w", None)


def test_a_failed_press_closes_the_window():
    from ik_chess import motion
    obj = SimpleNamespace(press_who="stale")
    real = motion._press
    try:
        def boom(self, xy, who):
            raise RuntimeError("press failed")
        motion._press = boom
        with pytest.raises(RuntimeError):
            motion._press_windowed(obj, (0, 0), "b")
        assert obj.press_who is None, "the window leaked past a failed press"
        motion._press = lambda self, xy, who: None
        motion._press_windowed(obj, (0, 0), "w")
        assert obj.press_who == "w", "after a successful press the lift off the button is still inside the segment (the path kind closes it)"
    finally:
        motion._press = real


def test_the_tap_exemption_follows_the_segment():
    tap = S.Tap.__new__(S.Tap)
    tap.mos = [SimpleNamespace(press_who=None, _kind="press"), SimpleNamespace(press_who="b", _kind="press"), SimpleNamespace(press_who="b", _kind="carry")]
    assert S.PRESS_KINDS == ("press", "retreat")
    assert not tap.btn_exempt("btn_b", 0), "arm 0 is not pressing"
    assert tap.btn_exempt("btn_b", 1) and not tap.btn_exempt("btn_w", 1) and not tap.btn_exempt("clock", 1)
    assert not tap.btn_exempt("btn_b", 2), "the press segment is over (kind carry)"


def test_the_tip_exemption_covers_only_a_tip_inside_the_press_above_min_clear():
    """#358, the user's decision (2026-12-02, "1) a."): the closed jaw TIP may come closer than 5 mm to the clock case ONLY during the press, never nearer than MIN_CLEAR (0.6 mm)."""
    assert S.tip_exempt(True, True, 0.0027), "the Na3 tip at 2.7 mm during the press is exempt"
    assert not S.tip_exempt(True, False, 0.0027), "LEAK 1: a tip under 5 mm OUTSIDE the press must still fail"
    assert not S.tip_exempt(False, True, 0.0027), "LEAK 2: a non-tip part under 5 mm DURING the press must still fail"
    assert not S.tip_exempt(True, True, 0.0005), "LEAK 3: a tip under MIN_CLEAR (0.6 mm) must still fail"
    assert not S.tip_exempt(True, True, -0.0005), "a tip in contact must still fail"
    assert S.tip_exempt(True, True, 0.0006), "exactly MIN_CLEAR is allowed (the planner's own floor)"


def test_tip_use_logs_and_applies_the_same_rule_on_stubs():
    import numpy as np
    tap = S.Tap.__new__(S.Tap)
    tap.n_ticks, tap.tip_log = 7, []
    tap.mos = [SimpleNamespace(press_who="w", _kind="press"), SimpleNamespace(press_who=None, _kind="press"), SimpleNamespace(press_who="w", _kind="carry")]
    tap.rb = [{"site": 0}] * 3
    pm = SimpleNamespace(geom_bodyid=[0, 1, 2], body=lambda i: SimpleNamespace(name=["r0_gripper", "r0_moving_jaw_so101_v1", "r0_wrist_flex"][i]))
    pd = SimpleNamespace(site_xpos=[np.zeros(3)], geom_xpos=[np.array([0.001, 0, 0]), np.array([0.0, 0.007, 0]), np.array([0.05, 0, 0])])
    assert tap.tip_use(pm, pd, 0, 0, 0.0027) and tap.tip_use(pm, pd, 1, 0, 0.0044), "the pressing tip and the moving jaw tip, arm 0 inside its press"
    assert not tap.tip_use(pm, pd, 2, 0, 0.0027), "a wrist geom 50 mm from the TCP is not a tip"
    assert not tap.tip_use(pm, pd, 0, 1, 0.0027), "arm 1 is not pressing"
    assert not tap.tip_use(pm, pd, 0, 2, 0.0027), "arm 2 has press_who but is not in the press segment (kind carry)"
    assert not tap.tip_use(pm, pd, 0, 0, 0.0004), "under MIN_CLEAR"
    assert [t[2] for t in tap.tip_log] == [2.7, 4.4], tap.tip_log


def test_real_press_the_tip_at_about_2_7_mm_passes_and_is_logged(tmp_path):
    """Long arm, Na3 on b57 (carry off so only the press matters): the closed tip is ~2.7 mm from the clock case at the press. It used to be a neighbour_clearance violation (#358); now the exemption applies, is
    logged with the measured tip clearance, and every other part stays at 5 mm or more."""
    env = dict({k: v for k, v in os.environ.items() if not k.startswith("IK_")}, PYTHONPATH="", MUJOCO_GL="osmesa")
    out = tmp_path / "press"
    r = subprocess.run([sys.executable, str(HERE / "scripts" / "scorecard.py"), "--arm", "long", "--board", "b57", "--game", "tour_k", "--seed", "1", "--max-plies", "1", "--no-low-carry", "--out", str(out)],
                       env=env, cwd=str(HERE.parent), capture_output=True, text=True, timeout=3000)
    assert r.returncode == 0, r.stderr[-2000:]
    row = [json.loads(x) for x in (out / "rows.jsonl").read_text().splitlines() if x][0]
    ex = row["tip_exemption"]
    assert ex and ex["n"] > 0 and 2.0 <= ex["min_mm"] <= 3.5, ex
    assert row["violations"]["neighbour_clearance"] == 0, row["violations"]
    assert row["min_clear_mm"]["clock"] >= 5.0, row["min_clear_mm"]
