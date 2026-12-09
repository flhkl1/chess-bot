"""Builds calib/fastmove_poses_long.json: per source square, the grasp poses (jaw heading, tilt) from which the fast mover's carry really lifts to the
carry height and plans, found with the full planner on a bare board (#578). fastmove tries those poses first; the table only orders the search,
the neighbours still veto at run time.

  python -m real.pose_table build d8 e8 ...      (cwd: the repo root; prints the entries as JSON)
  python -m real.pose_table merge OUT.json part1.json part2.json ...
A square has three lists, by the direction of the destination's file offset ("0" straight on, "+" towards higher files, "-" lower): the poses that plan to
a destination three squares away in that direction (straight, or two files over and two ranks on) within the 15 deg tilt gate, the fastest motion first
(at most KEEP of them): the runtime tries them in that order, and the first that plans is the move (the cap is 10 s, a match has no slow planner behind it).
The mover is the queen (the tallest, widest-gripped piece: the hardest to lift); a king stands on a4 and h4."""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import chess
import numpy as np

KEEP = 8                 # poses kept per direction
TILT_GATE = 15.05        # deg: the jaw's tilt on every tick but the transit (15 deg and 0.05 of IK rounding)
ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "calib" / "fastmove_poses_long.json"


def destinations(sq: str) -> list[str]:
    f, r = chess.square_file(chess.parse_square(sq)), chess.square_rank(chess.parse_square(sq))
    step = -1 if r >= 4 else 1
    out = []
    for df, dr in ((0, 3), (2, 2), (-2, 2)):
        ff, rr = f + df, r + step * dr
        if not 0 <= ff <= 7:
            ff = f - df
        out.append(chess.square_name(chess.square(ff, rr)))
    return out


def direction(src: str, dst: str) -> str:
    d = chess.square_file(chess.parse_square(dst)) - chess.square_file(chess.parse_square(src))
    return "0" if d == 0 else ("+" if d > 0 else "-")


def _board(sq):
    color = chess.BLACK if chess.square_rank(chess.parse_square(sq)) >= 4 else chess.WHITE
    b = chess.Board(None)
    b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.QUEEN, color))
    b.set_piece_at(chess.A4, chess.Piece(chess.KING, chess.WHITE))
    b.set_piece_at(chess.H4, chess.Piece(chess.KING, chess.BLACK))
    b.turn = color
    return b


def _ready(tw):
    q = np.asarray(tw.ready_q(), float).copy()
    q[4] = 0.0
    return q


def enumerate_poses(tw, cfg, FM, sq: str, dst: str):
    """-> [(heading, tilt, place heading, place tilt)]: every grasp pose whose carry plans on the bare board, with the place it planned."""
    q = _ready(tw)
    FM._POSES["t"] = {}                       # build without the table: it would only reorder the exhaustive search
    FM._IK_MEMO.clear()
    FM.POSE_LOG = []
    try:
        FM.plan(tw, _board(sq), chess.Move(chess.parse_square(sq), chess.parse_square(dst)), q, cfg, q_end=q, cap_s=None)
    except FM.FastPlanError:
        pass                                       # the exhaustive search ends without a plan by design
    got = list(dict.fromkeys(FM.POSE_LOG))
    FM.POSE_LOG = None
    FM._POSES.clear()
    return got


def time_pose(tw, cfg, FM, sq: str, dst: str, pose):
    """-> (motion s, jaw tilt deg on every tick but the transit) of the plan that takes exactly this pose pair; None when it does not plan."""
    hd, tp, phd, ptd = pose
    q = _ready(tw)
    real = FM._pose_table
    FM._pose_table = lambda tw_, s_, d_: [(hd, tp, (phd, ptd))]
    try:
        p = FM.plan(tw, _board(sq), chess.Move(chess.parse_square(sq), chess.parse_square(dst)), q, cfg, q_end=q, cap_s=None)
    except FM.FastPlanError:
        return None
    finally:
        FM._pose_table = real
    tilt = max(abs(tw.kin.tilt_yaw_deg(x[:5])[0]) for x, k in zip(p.traj, p.kinds) if k != "move")
    return float(p.duration_s), float(tilt)


def best_poses(tw, cfg, FM, sq: str, dst: str):
    """The poses of enumerate_poses within the tilt gate, the fastest first: [[heading, tilt, place heading, place tilt], ...] (at most KEEP)."""
    timed = []
    for pose in enumerate_poses(tw, cfg, FM, sq, dst):
        r = time_pose(tw, cfg, FM, sq, dst, pose)
        if r is not None and r[1] <= TILT_GATE:
            timed.append((round(r[0], 1), abs(pose[1]), list(pose)))
    return [p for _, _, p in sorted(timed, key=lambda t: t[:2])[:KEEP]]


def build_square(tw, cfg, FM, sq: str, only=None):
    """-> {"0": [[heading, tilt, place heading, place tilt], ...], "+": ..., "-": ...}: per destination direction, the poses that plan, fastest first."""
    return {direction(sq, dst): best_poses(tw, cfg, FM, sq, dst) for dst in destinations(sq) if only is None or direction(sq, dst) in only}


def _twin():
    from real import fastmove as FM
    from real.boardlayout import load_model
    from real.config import Config
    from real.twin import Twin
    os.chdir(ROOT)
    cfg = Config.load(str(ROOT / "calib" / "ik_real_long.json"))
    tw = Twin(cfg, load_model(cfg.board_model))
    FM.set_speeds(cfg)
    FM.PLAN_BUDGET_S = 1e9
    return FM, cfg, tw


_CTX = {}


def _work(job):
    sq, dst = job
    return sq, direction(sq, dst), best_poses(_CTX["tw"], _CTX["cfg"], _CTX["FM"], sq, dst)


def main(argv):
    if argv[0] == "build":
        FM, cfg, tw = _twin()
        res = {}
        for sq in argv[1:]:
            t0 = time.time()
            res[sq] = build_square(tw, cfg, FM, sq)
            print(sq, f"{time.time() - t0:.0f} s", res[sq], flush=True)
        print("JSON", json.dumps(dict(poses=res)))
    elif argv[0] == "pool":                    # pool N OUT.json SQ...: one worker per (square, direction); writes the merged table
        import multiprocessing as mp
        FM, cfg, tw = _twin()
        jobs = [(sq, dst) for sq in argv[3:] for dst in destinations(sq)]

        _CTX.update(FM=FM, cfg=cfg, tw=tw)
        poses = {}
        with mp.get_context("fork").Pool(int(argv[1])) as pool:
            for sq, d, r in pool.imap_unordered(_work, jobs, chunksize=1):
                poses.setdefault(sq, {})[d] = r
                print(sq, d, r, flush=True)
        meta = dict(pan_xy=[round(float(x), 5) for x in np.asarray(tw.kin.pan_xy, float)[:2]], tallest=float(tw.L.tallest), piece="queen",
                    note="grasp poses [heading deg, tilt deg, place heading, place tilt] per source square, fastest first (real/pose_table.py)")
        Path(argv[2]).write_text(json.dumps(dict(meta=meta, poses={k: dict(sorted(v.items())) for k, v in sorted(poses.items())}), indent=0) + "\n")
    elif argv[0] == "merge":
        poses = {}
        for p in argv[2:]:
            poses.update(json.loads(Path(p).read_text())["poses"])
        FM, cfg, tw = _twin()
        meta = dict(pan_xy=[round(float(x), 5) for x in np.asarray(tw.kin.pan_xy, float)[:2]], tallest=float(tw.L.tallest), piece="queen",
                    note="grasp poses [heading deg, tilt deg] per source square that lift to the carry height on a bare board (real/pose_table.py)")
        Path(argv[1]).write_text(json.dumps(dict(meta=meta, poses=dict(sorted(poses.items()))), indent=0) + "\n")


if __name__ == "__main__":
    main(sys.argv[1:])
