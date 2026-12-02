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


def test_outside_the_press_window_nothing_is_exempt():
    for who in (None, "", "x"):
        assert not any(S.button_exempt(b, who) for b in ("btn_w", "btn_b", "clock"))


def test_the_window_closes_when_the_press_ends_and_when_it_raises():
    from ik_chess import motion
    seen = []
    obj = SimpleNamespace(press_who="stale")
    real = motion._press
    try:
        motion._press = lambda self, xy, who: seen.append(self.press_who)
        motion._press_windowed(obj, (0, 0), "w")
        assert seen == ["w"] and obj.press_who is None

        def boom(self, xy, who):
            raise RuntimeError("press failed")
        motion._press = boom
        with pytest.raises(RuntimeError):
            motion._press_windowed(obj, (0, 0), "b")
        assert obj.press_who is None, "the window leaked past a failed press"
    finally:
        motion._press = real


def test_the_tap_exemption_follows_the_window():
    tap = S.Tap.__new__(S.Tap)
    tap.mos = [SimpleNamespace(press_who=None), SimpleNamespace(press_who="b")]
    assert not tap.btn_exempt("btn_b", 0), "arm 0 is not pressing"
    assert tap.btn_exempt("btn_b", 1) and not tap.btn_exempt("btn_w", 1) and not tap.btn_exempt("clock", 1)


def test_real_press_the_clock_body_within_5_mm_still_fails(tmp_path):
    env = dict({k: v for k, v in os.environ.items() if not k.startswith("IK_")}, PYTHONPATH="", MUJOCO_GL="osmesa")
    out = tmp_path / "press"
    r = subprocess.run([sys.executable, str(HERE / "scripts" / "scorecard.py"), "--arm", "long", "--board", "b57", "--game", "tour_k", "--seed", "1", "--max-plies", "1", "--no-low-carry", "--out", str(out)],
                       env=env, cwd=str(HERE.parent), capture_output=True, text=True, timeout=3000)
    assert r.returncode == 0, r.stderr[-2000:]
    row = [json.loads(x) for x in (out / "rows.jsonl").read_text().splitlines() if x][0]
    w = row["min_where"]["clock"]
    assert w["kind"] == "press" and w["piece"].startswith("clock/") and w["mm"] < 5.0, w
    assert row["violations"]["neighbour_clearance"] == 1, row["violations"]
