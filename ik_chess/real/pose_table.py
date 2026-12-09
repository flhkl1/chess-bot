"""Builds calib/fastmove_poses_long.json: per source square, the grasp poses (jaw heading, tilt) from which the fast mover's carry really lifts to the
carry height and plans, found with the full planner on a bare board (#578). fastmove tries those poses first; the table only orders the search,
the neighbours still veto at run time.

  python -m real.pose_table build d8 e8 ...      (cwd: the repo root; prints the entries as JSON)
  python -m real.pose_table merge OUT.json part1.json part2.json ...
A square has three lists, by the direction of the destination's file offset ("0" straight on, "+" towards higher files, "-" lower): the poses that plan to
a destination three squares away in that direction (straight, or two files over and two ranks on), in the order the search found them.
The mover is the queen (the tallest, widest-gripped piece: the hardest to lift); a king stands on a4 and h4."""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import chess
import numpy as np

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


def build_square(tw, cfg, FM, sq: str):
    """-> {"0": [[heading, tilt], ...], "+": ..., "-": ...}: per destination direction, the poses that plan."""
    color = chess.BLACK if chess.square_rank(chess.parse_square(sq)) >= 4 else chess.WHITE
    out = {}
    FM._POSES["t"] = {}                       # build without the table: it would only reorder the exhaustive search
    for dst in destinations(sq):
        b = chess.Board(None)
        b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.QUEEN, color))
        b.set_piece_at(chess.A4, chess.Piece(chess.KING, chess.WHITE))
        b.set_piece_at(chess.H4, chess.Piece(chess.KING, chess.BLACK))
        b.turn = color
        q = np.asarray(tw.ready_q(), float).copy()
        q[4] = 0.0
        FM._IK_MEMO.clear()
        FM.POSE_LOG = []
        try:
            FM.plan(tw, b, chess.Move(chess.parse_square(sq), chess.parse_square(dst)), q, cfg, q_end=q, cap_s=None)
        except FM.FastPlanError:
            pass                                       # the exhaustive search ends without a plan by design
        out[direction(sq, dst)] = [[hd, tp, phd, ptd] for hd, tp, phd, ptd in dict.fromkeys(FM.POSE_LOG)]
        FM.POSE_LOG = None
    FM._POSES.clear()                          # reload the file on the next plan
    return out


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


def main(argv):
    if argv[0] == "build":
        FM, cfg, tw = _twin()
        res = {}
        for sq in argv[1:]:
            t0 = time.time()
            res[sq] = build_square(tw, cfg, FM, sq)
            print(sq, f"{time.time() - t0:.0f} s", res[sq], flush=True)
        print("JSON", json.dumps(dict(poses=res)))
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
