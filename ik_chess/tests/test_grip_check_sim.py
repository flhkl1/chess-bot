"""The sim's log-only grip check (Motion._close feeds ik_chess.grip_check.GripWatch with the sim jaw): a real pick logs a 'holding' verdict, a pick beside the piece logs 'nothing', and the check never changes the
outcome. Run from ik_chess/ (a SimWorld is about 1 GB: use dibs): python -m pytest tests/test_grip_check_sim.py -q"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _world():
    L = layout_for(0.057, "long", two_robots=True, border=0.025).with_(piece_set="kripner", piece_scale=1.0)
    w = SimWorld(L, seed=3, arm="long")
    w.reset_arms()
    mo = Skills(w, 0, log=lambda *a: None)
    name = next(n for n in w.names if w.typ[n] == "P" and w.white[n] == L.robot_white[0])
    return w, mo, name


# No xfail since PR #610: at the long arm's default lift floor (the shoulder mount, -50 deg; user 2026-12-10: "Please remove any hard limits in the code that
# would have prevented such planning.") this pawn is held under the servo-lag default; at the spring's -7 deg floor (IK_SPRING=spring70) the jaw still
# closes beside it (#523), as on main (A/B 2026-12-11, PR #610)
def test_a_real_pick_logs_a_holding_verdict_and_holds():
    w, mo, name = _world()
    mo.pick(name, w.pos(name)[:2])
    closes = [e for e in mo.grip_events if e["event"] == "grip_close"]
    assert closes and closes[-1]["verdict"] == "holding", mo.grip_events
    assert mo.held == name and "load_pct" in closes[-1]


def test_a_pick_beside_the_piece_logs_nothing_and_still_fails_as_before():
    w, mo, name = _world()
    off = w.pos(name)[:2] + np.array([0.03, 0.0])          # 30 mm to the side: the jaws close on air
    try:
        mo.pick(name, off)
        raised = False
    except Fail as e:
        raised = "closed on nothing" in str(e.why) or e.phase in ("grasp", "plan_grasp")
    verdicts = [e["verdict"] for e in mo.grip_events if e["event"] == "grip_close"]
    assert raised or mo.held != name
    assert "holding" not in verdicts, verdicts


def test_a_jaw_closing_beside_the_pawn_is_never_reported_holding():
    """offset agent's #293 case (the jaw closes beside the pawn and pushes it): kripner pawn, long arm, aim 6 and 9 mm off the pawn along x. The sim's own close check already fails these as 'closed on nothing'
    (dibs 6201: >= 4 mm); the log-only grip check must agree and never say 'holding'. At 2 mm the pick still grips the pawn after nudging it 2-3 mm: a hold, and position/force cannot tell that from a clean one."""
    for off in (0.006, 0.009):
        w, mo, name = _world()
        try:
            mo.pick(name, w.pos(name)[:2] + np.array([off, 0.0]))
        except Fail:
            pass
        verdicts = [e["verdict"] for e in mo.grip_events if e["event"] == "grip_close"]
        assert "holding" not in verdicts, (off, verdicts, mo.held)
