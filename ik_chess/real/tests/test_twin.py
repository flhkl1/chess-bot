import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.config import Config
from real.twin import Twin
from real.tests.test_boardlayout import make_model


@pytest.fixture(scope="module")
def twin():
    cfg = Config(arm="long")
    bm = make_model("black", cx=0.0, cy=242.4, yaw_files=180.0, z=0.0235 * 1000)
    return Twin(cfg, bm)


def test_ready_pose_reachable(twin):
    q = twin.ready_q()
    assert q.shape == (6,) and np.isfinite(q).all()
    assert twin.tcp_of(q)[2] > 0.1


@pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece")
def test_plan_pawn_move_dry(twin):
    q0 = twin.ready_q()
    b = chess.Board()
    b.push_uci("e2e4")
    plan = twin.plan_move(b, chess.Move.from_uci("e7e5"), q0)
    print(plan.summary())
    assert plan.ok, plan.why
    assert len(plan.traj) > 200 and plan.checkpoints
    assert np.abs(plan.traj[0] - q0).max() < 1e-6


# ---- the wrist camera's housing (game 1, 2026-11-21 18:49: it hit the shoulder carrying the rook h8-f8) ------------------
T_GRIPPER_CAM = [[0.98109, -0.09591, -0.16815, 0.00305], [-0.17676, -0.79796, -0.57621, 0.04876],
                 [-0.07891, 0.59503, -0.79982, -0.06772], [0.0, 0.0, 0.0, 1.0]]          # calib/wrist_hand_eye.json, 15:01
HOUSING = {"box_cam_mm": [-16, 36, -33, 25, -26, 6], "bracket_mm": [[[0, 20, -10], [10, 40, -38], 6]]}
REST_DEG = [-2.9, -99.83, 89.64, -99.94, 11.8, -9.5]                                        # Jack's parking pose
STALL = [-0.42, -0.591, 0.625, 1.543, 2.078, -0.022]                                         # measured at t=291.4


@pytest.fixture(scope="module")
def housed(tmp_path_factory):
    import json
    he = tmp_path_factory.mktemp("he") / "wrist_hand_eye.json"
    he.write_text(json.dumps({"T_gripper_cam": T_GRIPPER_CAM}))
    cfg = Config(arm="stock", hand_eye=str(he), home_q_deg=REST_DEG, wrist_roll_max_deg=57.0,
                 setup={"wrist_housing": HOUSING, "arm_raise": 0.0431})
    bm = make_model("black", cx=-12.2, cy=250.8, yaw_files=180.0, z=13.5)
    return Twin(cfg, bm)


def test_housing_is_in_the_twin_and_checked_against_the_arm(housed):
    from ik_chess.arm import HOME_Q
    cl = housed.mo.cl
    assert [cl.pm.geom(g).name for g in cl.mount_g] == ["r0_wristmount_0", "r0_wristmount_1"]
    d, who = cl.min_dist(np.r_[HOME_Q[:5], 0.0], detail=True)
    assert d > 0.005, who                                    # parked: clear of the arm
    d, who = cl.min_dist(np.array(STALL), detail=True)
    assert d < 0 and "wristmount" in who[0], who             # the pose the real arm stalled in reads as a collision


def test_wrist_roll_ceiling_reaches_planner_and_safety(housed):
    from ik_chess import arm as _arm
    assert housed.jhi[4] <= np.radians(57.0) + 1e-9           # the safety limits (Session builds Limits from jlo/jhi)
    assert _arm.HI[4] < np.radians(57.0)                      # the planner's IK clip


# ---- cb-rix3: Nov 21's refiner bug (17:20): every grasp was planned at the square centre ---------------------------------------
from ik_chess import arm as _A  # noqa: E402
_PRISTINE = (_A.HOME_Q.copy(), _A.LO.copy(), _A.HI.copy())      # the planner's module-level limits before any Twin of this module was built


def _build_twin():
    """A Twin built from the PRISTINE planner globals: Twin() narrows ik_chess.arm.LO/HI in place and the conftest restores them per MODULE only, so a twin built after another one in the same process planned differently (offset +2 mm: passes alone, press-range refusal after other tests; bisect 2026-11-25, issue filed)."""
    _A.HOME_Q[:], _A.LO[:], _A.HI[:] = _PRISTINE
    cfg = Config(arm="long")
    bm = make_model("black", cx=0.0, cy=242.4, yaw_files=180.0, z=0.0235 * 1000)
    return Twin(cfg, bm)


@pytest.fixture()
def fresh_twin():
    """A Twin built for ONE test, from the pristine planner globals (isolation: the offset grasp cases are marginal physics)."""
    return _build_twin()


def test_a_plan_does_not_depend_on_the_plans_before_it_on_the_same_twin(fresh_twin):
    """#330: the +2 mm e7 plan after another plan, and after a FAILED plan (the tight pair), equals the plan on a fresh twin: same outcome and the same joint stream under numpy's default allclose."""
    other, failed = _build_twin(), _build_twin()
    b = chess.Board()
    b.push_uci("e2e4")
    mv = chess.Move.from_uci("e7e5")
    plus2 = lambda t: {"e7": t.L.square_xy("e7") + np.array([0.002, 0.0])}
    tight = lambda t: {"e7": t.L.square_xy("e7") + np.array([0.0045, -0.002]), "d7": t.L.square_xy("d7") + np.array([0.003, 0.002])}
    other.plan_move(b, mv, other.ready_q(), None)                       # another plan first
    failed.plan_move(b, mv, failed.ready_q(), tight(failed))            # a plan that fails first
    ref = fresh_twin.plan_move(b, mv, fresh_twin.ready_q(), plus2(fresh_twin))
    for t in (other, failed):
        p = t.plan_move(b, mv, t.ready_q(), plus2(t))
        assert (p.ok, p.why) == (ref.ok, ref.why) and p.traj.shape == ref.traj.shape and np.allclose(p.traj, ref.traj)


def test_the_refiner_returns_xy_and_a_score_not_the_bare_xy(twin):
    """The planner unpacks `est, score = refiner(...)`. The twin returned just the xy until 17:20 on Nov 21, so est = x and score = y: a '238 mm shift' the planner rejected and EVERY grasp was planned at the
    square centre (the 16:51 pawn, 6 mm off centre, could not be planned)."""
    c = twin.L.square_xy("e7")
    twin._offsets = {"e7": c + np.array([0.004, -0.003])}
    est, score = twin._refiner(None, "p", c)
    assert score == 1.0 and np.allclose(est, c + [0.004, -0.003])
    est, score = twin._refiner(None, "p", twin.L.square_xy("a7"))
    assert score == 0.0 and np.allclose(est, twin.L.square_xy("a7"))
    twin._offsets = {}


@pytest.mark.parametrize("shift_mm", [
    pytest.param({"e7": (4.5, -2.0), "d7": (3.0, 2.0)}, marks=pytest.mark.xfail(strict=True, reason="#336: two adjacent pawns 3-5 mm closer than nominal leave no safe grasp (best clearance 0.5 mm); the relaxed-tier grasp misses and the retry pushes the pawn 16 mm instead of an announced adjust of the blocker or a refusal before contact")),
    pytest.param({"e7": (2.0, 0.0)}, marks=pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece")), pytest.param({"e7": (0.0, -3.0)}, marks=pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece"))])
def test_measured_offsets_put_every_piece_where_it_stands_and_the_grasp_aims_there(fresh_twin, shift_mm):
    twin = fresh_twin
    """Every piece with a measured offset stands there in the twin (so the neighbour clearance sees where it really is), and the pick refines onto the measured centre (cb-rix3)."""
    b = chess.Board()
    b.push_uci("e2e4")
    off = {sq: twin.L.square_xy(sq) + np.array(d) * 1e-3 for sq, d in shift_mm.items()}
    twin._offsets = dict(off)
    twin._begin(twin.ready_q(), b)
    for sq, xy in off.items():
        n = twin.player.sq2name[sq]
        assert np.allclose(twin.w.pos(n)[:2], xy, atol=1e-6), sq
    lines = []
    old_log, twin.mo.log = twin.mo.log, (lambda *a: lines.append(" ".join(str(x) for x in a)))
    try:
        plan = twin.plan_move(b, chess.Move.from_uci("e7e5"), twin.ready_q(), off)
    finally:
        twin.mo.log = old_log
    assert plan.ok, plan.why
    assert not any("the slide would meet a neighbour" in x for x in lines), "the grasp heading's fixed-pad slide was refused (the pad stays ~6 mm off the piece and the jaw closes on a pushed piece or on nothing)"
    look = [r for r in twin.mo.refine_log if np.allclose(r["est"], off["e7"], atol=1e-6)]
    assert look and look[0]["score"] == 1.0, "the grasp was not aimed at the measured centre"


@pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece")
def test_a_pick_that_cannot_apply_the_refined_centre_never_descends_at_the_unrefined_one(fresh_twin):
    twin = fresh_twin
    """cb-rix3, the silent fallback (debug job 6156): the planner aims at the square centre (the aim is forced back to the centre here, as when the cameras gave no prior), the wrist look says the
    pawn is 2 mm toward f7, the shifted column is refused because its fixed-pad slide would meet the neighbour, the re-planned heading (yaw 220) cannot be bridged from the hover, and the pick used to
    descend at the UNREFINED centre because the shift was 'only' under 5 mm: the jaw closed beside the pawn, pushed it, never held it, and the move ended 'verify_target: target e5 not occupied'.
    A shift over the grasp tolerance (derived: (open_extra - 2 x stand-off) / 2 = 1.7 mm) must end either in a successful pick from a re-plan on the measured centre, or in a refusal that says why."""
    b = chess.Board()
    b.push_uci("e2e4")
    off = {"e7": twin.L.square_xy("e7") + np.array([0.002, 0.0])}
    real_begin = twin._begin

    def begin_aiming_at_the_centre(*a, **k):
        real_begin(*a, **k)
        twin.player.estimate = lambda name, sq: twin.L.square_xy(sq)          # the cameras' prior is not used for the aim, only the hover look sees the offset
    twin._begin = begin_aiming_at_the_centre
    try:
        plan = twin.plan_move(b, chess.Move.from_uci("e7e5"), twin.ready_q(), off)
    finally:
        twin._begin = real_begin
        twin.player.__dict__.pop("estimate", None)
    assert plan.ok or "refined centre" in plan.why, f"descended at the unrefined centre: {plan.why}"


@pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece")
def test_a_missed_grasp_does_not_retry_and_push_the_piece_again(fresh_twin):
    """#336 (a): the tight-pair case misses at the first close (the jaw pushes the pawn 3.4 mm); the planner then retried from a STALE measurement (the twin's refiner returns the camera's
    original position), re-slid onto the pushed pawn and moved it 16.4 mm in total. An offline plan cannot retry on a world it changed: a miss ends the plan (the real Session re-looks and
    re-plans after an abort). Contact budget: the mover ends within 5 mm of where it stood."""
    twin = fresh_twin
    b = chess.Board()
    b.push_uci("e2e4")
    off = {"e7": twin.L.square_xy("e7") + np.array([0.0045, -0.002]), "d7": twin.L.square_xy("d7") + np.array([0.003, 0.002])}
    plan = twin.plan_move(b, chess.Move.from_uci("e7e5"), twin.ready_q(), off)
    name = twin.player.sq2name.get("e7") or twin.player.sq2name.get("e5")
    start = off["e7"]
    if plan.ok:
        return                                        # grasped and moved: nothing was pushed twice
    moved = float(np.linalg.norm(twin.w.pos(name)[:2] - start)) * 1000
    assert moved <= 5.0, f"the planner touched the pawn again after a miss: it ended {moved:.1f} mm from where it stood ({plan.why})"


@pytest.mark.xfail(strict=True, reason="#336 (b): in this geometry NO single re-centre of the pair plans in the twin (job 6859: the mover and the neighbour both end 'jaw closed on nothing', the same marginal grasp), so the right outcome today is a refusal before contact; this turns green when the adjust path finds a solution (e.g. a two-step adjust or a lower-clearance-risk heading)")
def test_the_tight_pair_is_planned_by_adjusting_a_neighbour_first(fresh_twin):
    """#336 (b), the user's rule (FIDE 4.2.1: only on the robot's own move, announced): when the pawns on e7 and d7 stand too close for a safe grasp, the planner finds ONE announced re-centre
    (of the mover or a measured neighbour) after which the move plans, or refuses before any contact (no adjust helps)."""
    twin = fresh_twin
    b = chess.Board()
    b.push_uci("e2e4")
    off = {"e7": twin.L.square_xy("e7") + np.array([0.0045, -0.002]), "d7": twin.L.square_xy("d7") + np.array([0.003, 0.002])}
    adj, plan, sq = twin.plan_adjust_first(b, chess.Move.from_uci("e7e5"), twin.ready_q(), off)
    if adj is None:
        pytest.fail(f"no single adjust makes the tight pair plannable (last move plan: {None if plan is None else plan.why}): the caller must refuse before contact, but this case is expected to be solvable")
    assert adj.ok and adj.name == f"re-centre {sq}" and plan.ok
    assert sq != "e7", "the re-centre planned first is the MOVER's own square (e7), not a neighbour's: #336 (b) is about adjusting a NEIGHBOUR first (the mover re-centre is a different, working feature: with the stiff pads of #364 it makes this move plan)"
