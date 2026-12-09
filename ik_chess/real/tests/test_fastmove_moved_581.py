"""#581: the later legs of a fast plan check the pieces moved earlier in it where they STAND NOW.

FM.plan plans a move as a list of jobs (the taken piece to the robot's tray, the main move, the rook of a castle) and then the way back to
rest. The twin still has the pieces moved by earlier jobs on their OLD squares while it plans, so every later job (and the return) used to
ignore them all: nothing ever checked a king on g1 against the rook leg of e1g1 (11.8 mm inside it, measured tick by tick), nor the piece just
put in the tray against the arm leaving it, nor the moved piece at its destination against the way home.

The checker here is independent of the planner: it replays the finished plan against a TRUE world. During job k the pieces of the jobs before
it stand at their destinations (the board square, or the tray slot), the piece of job k is the one in the jaw (ignored: it rides in it, or the
open jaw stands around it), and every other piece stands on its square; on the way back to rest every moved piece stands at its destination.
Every tick is checked, none skipped, against the same bound the planner uses (FM.MIN_CLEAR). Builds the long rig's real twin (MuJoCo)."""
import os
from pathlib import Path

import chess
import numpy as np
import pytest

from real import fastmove as FM

ROOT = Path(__file__).resolve().parents[3]
CFG = ROOT / "calib" / "ik_real_long.json"
pytestmark = pytest.mark.skipif(not (ROOT / "calib" / "piece_profiles_long.json").exists(), reason="needs the long rig's wooden-set profiles")

OPEN_W = "r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/3P1N2/PPP2PPP/RNBQK2R w KQkq - 0 5"      # white may castle short (f1, g1 empty)
OPEN_B = "r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/3P1N2/PPP2PPP/RNBQ1RK1 b kq - 0 5"       # black may castle short: e8g8 next to the long arm's base (#542)


@pytest.fixture(scope="module")
def long_twin():
    from real.boardlayout import load_model
    from real.config import Config
    from real.twin import Twin
    cwd = os.getcwd()
    os.chdir(ROOT)                                  # the rig's config names its files relative to the repo root
    try:
        cfg = Config.load(str(CFG))
        tw = Twin(cfg, load_model(cfg.board_model))
    finally:
        os.chdir(cwd)
    FM.set_speeds(cfg)
    yield cfg, tw
    FM.set_speeds(None)


@pytest.fixture(autouse=True)
def _no_budget(monkeypatch):
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 120.0)       # a cold grasp-IK memo on a shared runner: the rig's 2.5 s search budget is not tested here


def _rest(tw):
    q = np.asarray(tw.ready_q(), float).copy()
    q[4] = 0.0                                             # FastHands' rest pose
    return q


def _jobs(tw, board, mv, tray_idx=None):
    """[(name, destination (x, y, z))] of the plan's jobs, in order: derived here from the move, not from the planner."""
    L = tw.L
    sq = lambda s: chess.square_name(s)
    out = []
    if board.is_capture(mv):
        vsq = mv.to_square if not board.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
        slot = np.asarray(L.tray_slot(0, tw.w.tray_next[0] if tray_idx is None else tray_idx), float)
        out.append((tw.player.sq2name[sq(vsq)], slot))
    to = np.asarray(L.square_xy(sq(mv.to_square)), float)
    out.append((tw.player.sq2name[sq(mv.from_square)], np.r_[to, L.top_at(to)]))
    if board.is_castling(mv):
        r = chess.square_rank(mv.from_square)
        rf, rt = ((7, 5) if chess.square_file(mv.to_square) == 6 else (0, 3))
        to = np.asarray(L.square_xy(sq(chess.square(rt, r))), float)
        out.append((tw.player.sq2name[sq(chess.square(rf, r))], np.r_[to, L.top_at(to)]))
    return out


def _job_ends(kinds):
    """Tick index just past each job: the end of the run of 'retreat' ticks that closes it."""
    ends = [i + 1 for i, k in enumerate(kinds) if k == "retreat" and (i + 1 == len(kinds) or kinds[i + 1] != "retreat")]
    return ends


def true_world_clearance(tw, board, mv, p, jobs):
    """Replay the plan `p` of `mv` on `board` against the true world. -> [(label, min clearance m, tick, who)] per job, then for the return to rest."""
    ends = _job_ends(p.kinds)
    assert len(ends) == len(jobs), f"{len(ends)} retreats for {len(jobs)} jobs: {p.kinds[::40]}"
    bounds = [0] + ends + [len(p.traj)]
    tw._begin(np.asarray(p.traj[0], float), board)
    res = []
    for k in range(len(jobs) + 1):
        for name, dst in jobs[:k]:
            tw.w.put(name, dst[:2], 0.0, z=float(dst[2]))                      # an earlier job's piece stands where it was put
        ign = (jobs[k][0],) if k < len(jobs) else ()
        best, at, who = 1.0, None, None
        for i in range(max(bounds[k], 1), bounds[k + 1]):
            d, w = tw.mo.cl.min_dist(np.asarray(p.traj[i], float), ignore=ign, detail=True, floor=False, statics=False)
            if d < best:
                best, at, who = float(d), i, w
        res.append((("job %d: %s" % (k, jobs[k][0])) if k < len(jobs) else "the return to rest", best, at, who[2:] if who else None))
    return res


def _rel_in_jaw(tw, p, c, name):
    """The piece's pose in the gripper body's frame at grasp tick c, as the executor holds it: its centre one grip radius from the TCP, pressed
    against the fixed pad (the piece stands where the twin has it now)."""
    import mujoco
    cl = tw.mo.cl
    gb = cl.rb["gbody"]
    for a, v in zip(cl.rb["qadr"], p.traj[c]):
        cl.pd.qpos[a] = v
    mujoco.mj_kinematics(cl.pm, cl.pd)
    T, Tp = np.eye(4), np.eye(4)
    T[:3, :3], T[:3, 3] = cl.pd.xmat[gb].reshape(3, 3), cl.pd.xpos[gb]
    Tp[:3, :3], Tp[:3, 3] = tw.w.mat(name), tw.w.pos(name)
    tcp = np.asarray(tw.kin.fk(p.traj[c][:5])[0], float)
    yaw = np.radians(tw.kin.tilt_yaw_deg(p.traj[c][:5])[1])
    Tp[:2, 3] = tcp[:2] - float(tw.mo.spec(name)[2]) * np.array([np.cos(yaw), np.sin(yaw)])
    return np.linalg.inv(T) @ Tp


def _held_gap(tw, q, name, rel):
    """(gap m, who) of the carried piece at tick pose q against every standing piece (the contact margin on it: held_seen); 1.0 = nothing near."""
    cl = tw.mo.cl
    _, who = cl.min_dist(np.asarray(q, float), held=name, rel=rel, ignore=(name,), statics=False, detail=True, held_seen=True)
    return float(cl.held_best), (who[2:] if who else None)


def true_world_carried(tw, board, mv, p, jobs):
    """The piece in the jaw (as the executor holds it: see _rel_in_jaw) against every piece standing during that job, tick by tick over the job's
    carry ticks: [(label, smallest gap m, tick, who)] per job. The pieces of the earlier jobs stand at their destinations, as in
    true_world_clearance. 1000 mm = nothing within the contact margin. This guards the CARRIED PIECE against its neighbours; the arm's own
    collisions (the #581 gripper in the king) are true_world_clearance's."""
    assert len(p.checkpoints) == len(jobs), f"{len(p.checkpoints)} grasps for {len(jobs)} jobs"
    bounds = [0] + _job_ends(p.kinds) + [len(p.traj)]
    tw._begin(np.asarray(p.traj[0], float), board)
    rows = []
    for k, (name, _) in enumerate(jobs):
        for n, dst in jobs[:k]:
            tw.w.put(n, dst[:2], 0.0, z=float(dst[2]))
        c = p.checkpoints[k][0]                                                # this job's grasp tick
        rel = _rel_in_jaw(tw, p, c, name)
        worst = (1.0, None, None)
        for i in (i for i in range(c, bounds[k + 1]) if p.kinds[i] == "carry"):
            g, who = _held_gap(tw, p.traj[i], name, rel)
            if g < worst[0]:
                worst = (g, i, who)
        rows.append((f"job {k}: {name} in the jaw", float(worst[0]), worst[1], worst[2]))
    return rows


def _check(long_twin, fen, uci, tray_idx=None):
    cfg, tw = long_twin
    board = chess.Board(fen)
    mv = chess.Move.from_uci(uci)
    try:
        p = FM.plan(tw, board, mv, _rest(tw), cfg, tray_idx=tray_idx, q_end=_rest(tw), cap_s=None)
    except FM.FastPlanError as e:
        pytest.fail(f"no fast plan for {uci}: {str(e)[:1500]}")
    jobs = _jobs(tw, board, mv, tray_idx)
    rows = true_world_clearance(tw, board, mv, p, jobs)
    bad = [r for r in rows if r[1] < FM.MIN_CLEAR]
    return rows, bad, p


def _report(rows):
    return "; ".join(f"{lab}: {1000 * d:+.1f} mm at tick {at} ({who})" for lab, d, at, who in rows)


def test_the_rook_leg_of_a_castle_keeps_clear_of_the_king_on_its_new_square(long_twin):
    """e1g1: the rook goes h1 -> f1 past the king, which stands on g1 by then. Measured before the fix: the gripper up to 11.8 mm inside it
    over ticks 706-774 of the carry (the leg was planned with the king ignored). On the real arm that knocks the king over."""
    rows, bad, _ = _check(long_twin, OPEN_W, "e1g1")
    rook = next(r for r in rows if r[0].startswith("job 1"))
    assert rook[1] >= FM.MIN_CLEAR, f"the rook leg of e1g1 against the king on g1: {1000 * rook[1]:+.1f} mm at tick {rook[2]} ({rook[3]}); all: {_report(rows)}"
    assert not bad, f"below {1000 * FM.MIN_CLEAR:.1f} mm: {_report(bad)}"


@pytest.mark.parametrize("fen,uci,tray_idx", [          # measured 12-08: these plan and clear before and after the fix (guards, not RED)
    ("rnbqkbnr/pppppppp/6P1/8/8/8/PPPPPP1P/RNBQKBNR b KQkq - 0 1", "f7g6", 2),     # a capture next to the trays: the taken pawn on g6 to slot 2, the pawn ends on g6
    ("rnbqkbnr/pppppppp/6P1/8/8/8/PPPPPP1P/RNBQKBNR b KQkq - 0 1", "h7g6", 5),
    ("rnbqkbnr/pppppppp/5P2/8/8/8/PPPPP1PP/RNBQKBNR b KQkq - 0 1", "e7f6", 2),
    ("rnbqkbnr/pppppp1p/7P/8/8/8/PPPPPPP1/RNBQKBNR b KQkq - 0 1", "f8h6", 2),      # the bishop ends beside the trays
    ("rnbqkbnr/1ppppppp/8/p7/P7/8/1PPPPPPP/RNBQKBNR b KQkq - 0 2", "a8a7", None),   # an a8a7-like return to rest: the rook just put on a7
    ("rnbqkbnr/ppppppp1/8/8/8/8/PPPPPPPP/RNBQKBNR b KQkq - 0 1", "h8h7", None),
])
def test_captures_and_the_return_to_rest_keep_clear_of_the_pieces_just_put_down(long_twin, fen, uci, tray_idx):
    rows, bad, _ = _check(long_twin, fen, uci, tray_idx)
    assert not bad, f"below {1000 * FM.MIN_CLEAR:.1f} mm: {_report(bad)}"


def test_planning_leaves_the_twin_as_it_was(long_twin):
    """The moved pieces are modelled in the clearance object's own data: nothing is left behind (no override, no moved piece in the twin's world)."""
    cfg, tw = long_twin
    _check(long_twin, OPEN_W, "e1g1")
    assert getattr(tw, "_moved", {}) == {}
    assert "_sync" not in vars(tw.mo.cl)


def test_e8g8_next_to_the_base_keeps_the_arm_and_each_carried_piece_clear_within_15_deg_at_every_tick(long_twin, monkeypatch):
    """#542 / #578 / #581: black's short castle next to the long arm's base, the riskiest kind (two jobs, the king on g8 beside the rook's f8).
    Every tick of each job is replayed against the pieces as they stand DURING that job (the earlier job's piece at its destination, the
    piece of this job in the jaw): the arm, and then the carried king and the carried rook, all >= FM.MIN_CLEAR; and the jaw stays within 15 deg
    (0.05 deg of IK rounding) on every tick but the transit.
    What is validated, and what is not:
      - the ARM replay (true_world_clearance) is RED-validated on the #581 collision: on the pre-#582 planner it reads -12.3 mm at tick 725
        (r0_gripper / w_K_0, the e1g1 rook leg; ci-run 48221069298), and +15.2 mm with the fix.
      - the CARRIED check guards the carried piece against its neighbours (the d8f6 / f8c5 bar). It was blind to the #581 collision (the rook
        itself stayed clear; the gripper was in the king), so that collision says nothing about it; its own RED is the synthetic overlap test below.
    Measured margins at 6417bf84 (diag run 48221072978): the arm on the rook leg is 7.1 mm from the king on g8 (tick 1150); the carried rook is
    6.8 mm from b_P_2 (tick 1126); the carried king is more than 20 mm from everything."""
    monkeypatch.setattr(FM, "PLAN_BUDGET_S", 400.0)        # the king's lift next to the base searches ~80-110 s on a cold memo; the rig's 2.5 s budget is not tested here
    cfg, tw = long_twin
    rows, bad, p = _check(long_twin, OPEN_B, "e8g8")
    assert [r[0].split(":")[0] for r in rows] == ["job 0", "job 1", "the return to rest"], _report(rows)
    assert not bad, f"the arm is below {1000 * FM.MIN_CLEAR:.1f} mm: {_report(bad)}"
    board, mv = chess.Board(OPEN_B), chess.Move.from_uci("e8g8")
    carried = true_world_carried(tw, board, mv, p, _jobs(tw, board, mv))
    badc = [r for r in carried if r[1] < FM.MIN_CLEAR]
    assert not badc, f"a carried piece is below {1000 * FM.MIN_CLEAR:.1f} mm: {_report(badc)}; all: {_report(carried)}"
    tilt = max(abs(tw.kin.tilt_yaw_deg(q[:5])[0]) for q, k in zip(p.traj, p.kinds) if k != "move")
    assert tilt <= 15.05, f"e8g8: the jaw tilts {tilt:.2f} deg"


def test_a_standing_piece_in_the_carried_rooks_path_reads_as_an_overlap(long_twin):
    """The RED of the carried check, synthetic: after e1g1 is planned, a standing pawn is put right where the carried rook is at the middle tick
    of its carry (same body origin: the carried rook's own pose in the jaw). The carried gap must read an overlap (< 0); with the pawn on its
    own square the same tick reads clear (>= MIN_CLEAR)."""
    cfg, tw = long_twin
    board, mv = chess.Board(OPEN_W), chess.Move.from_uci("e1g1")
    p = FM.plan(tw, board, mv, _rest(tw), cfg, q_end=_rest(tw), cap_s=None)
    jobs = _jobs(tw, board, mv)
    clean = true_world_carried(tw, board, mv, p, jobs)[1]
    assert clean[1] >= FM.MIN_CLEAR, f"the unmodified plan must read clear first: {_report([clean])}"
    k, name = 1, jobs[1][0]
    bounds = [0] + _job_ends(p.kinds) + [len(p.traj)]
    c = p.checkpoints[k][0]
    ticks = [i for i in range(c, bounds[k + 1]) if p.kinds[i] == "carry"]
    i = ticks[len(ticks) // 2]
    tw._begin(np.asarray(p.traj[0], float), board)
    tw.w.put(*jobs[0][:1], jobs[0][1][:2], 0.0, z=float(jobs[0][1][2]))
    rel = _rel_in_jaw(tw, p, c, name)
    import mujoco
    cl = tw.mo.cl
    for a, v in zip(cl.rb["qadr"], p.traj[i]):
        cl.pd.qpos[a] = v
    mujoco.mj_kinematics(cl.pm, cl.pd)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cl.pd.xmat[cl.rb["gbody"]].reshape(3, 3), cl.pd.xpos[cl.rb["gbody"]]
    pos = (T @ rel)[:3, 3]                                      # where the carried rook's body origin is at tick i
    ghost = tw.player.sq2name["a2"]
    assert ghost not in (jobs[0][0], name)
    gap0, _ = _held_gap(tw, p.traj[i], name, rel)
    tw.w.put(ghost, pos[:2], 0.0, z=float(pos[2]))
    gap1, who = _held_gap(tw, p.traj[i], name, rel)
    assert gap0 >= FM.MIN_CLEAR, f"before: {1000 * gap0:.1f} mm"
    assert gap1 < 0.0, f"a pawn in the carried rook's place reads {1000 * gap1:.1f} mm ({who}) at tick {i}: the carried check cannot see an overlap"
