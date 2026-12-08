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
