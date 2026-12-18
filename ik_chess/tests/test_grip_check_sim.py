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


def _pad_contacts_at_close(w, mo, name):
    """Wrap mo._close: count the pad-piece contacts and their summed normal force at the END of the close (the instant the grip check judges)."""
    import mujoco
    pg = set(int(g) for g in mo.cl.piece_g[name])
    ag = set(int(g) for g in mo.cl.arm_g.tolist())
    seen = {}
    _close = mo._close

    def close_w(g_open, rate=1.2):
        r = _close(g_open, rate=rate)
        n, f, f6 = 0, 0.0, np.zeros(6)
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
                n += 1
                mujoco.mj_contactForce(w.m, w.d, i, f6)
                f += abs(float(f6[0]))
        seen.update(n=n, force_n=f)
        return r
    mo._close = close_w
    return seen


def test_a_jaw_closing_on_nothing_beside_the_pawn_is_never_reported_holding():
    """offset agent's #293 case, original intent (UNCHANGED): the jaw closes beside the pawn and touches nothing: kripner pawn, long arm, aim 9 and 12 mm off the pawn along x. The grip check must never say 'holding', and the
    run must really have touched nothing (zero pad-piece contacts at the end of the close), so this cannot pass by the jaws missing in some other way. (Before the stiff pads of #364 the 6 mm aim was also a clean miss; see the edge-pinch test below.)"""
    for off in (0.009, 0.012):
        w, mo, name = _world()
        seen = _pad_contacts_at_close(w, mo, name)
        try:
            mo.pick(name, w.pos(name)[:2] + np.array([off, 0.0]))
        except Fail:
            pass
        verdicts = [e["verdict"] for e in mo.grip_events if e["event"] == "grip_close"]
        assert seen.get("n") == 0, f"aim {off * 1000:.0f} mm: the jaws touched the pawn ({seen}); this case must be a pure miss, move the aim further out"
        assert "holding" not in verdicts, (off, verdicts, mo.held)


def test_a_jaw_closing_6_mm_beside_the_pawn_pinches_its_edge_and_the_verdict_matches_the_lift():
    """TEST-PREMISE CORRECTION (#364): with the old soft jaw a 6 mm aim was a clean miss ('closed on nothing', 0 contacts, #293). With the stiff pads at the rubber-band friction 0.8 the jaws pinch the pawn's edge
    (17 contacts, 12-14 N on each pad, the sim's own close check passes it). The grip check must then agree with the PHYSICAL outcome: pick AND carry: 'holding' only if the pawn really goes with the gripper (it
    arrives within 5 mm of the target square, upright); any other verdict only if the pawn is not held. Whether the real rubber pads pinch at 6 mm is for the user's real pawn grip test."""
    import chess
    w, mo, name = _world()
    seen = _pad_contacts_at_close(w, mo, name)
    sq = w.where[name][1]
    target_sq = sq[0] + str(int(sq[1]) + (2 if w.white[name] else -2))
    try:
        mo.pick(name, w.pos(name)[:2] + np.array([0.006, 0.0]))
    except Fail:
        pass
    verdicts = [e["verdict"] for e in mo.grip_events if e["event"] == "grip_close"]
    delivered = False
    if mo.held == name:
        try:
            mo.place(w.L.square_xy(target_sq), where=("sq", target_sq))
            delivered = bool(np.linalg.norm(w.pos(name)[:2] - w.L.square_xy(target_sq)) < 0.005 and w.tilt_deg(name) < 5.0)
        except Fail:
            delivered = False
    if "holding" in verdicts:
        assert delivered, f"the grip check said 'holding' but the pawn did not go with the gripper (held {mo.held}, contacts {seen}, at {w.pos(name)})"
    else:
        assert mo.held != name, f"the grip check said {verdicts} but the pawn IS held (contacts {seen})"
