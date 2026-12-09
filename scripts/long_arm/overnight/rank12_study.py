#!/usr/bin/env python3
"""Item 3 of #542: can the long arm work ranks 1-2 of the 42 mm board? (twin, the rig's config and corrected board model)

On the real arm at a1/h1 (2026-12-07) the planner turned a "vertical" jog into a 23-27 deg tilt (vertical is out of reach there), the
servos followed it (commanded - measured < 4.2 deg), and the jaw landed 13-20 mm too far out and touched the board. This study asks the
twin, square by square on ranks 1-2:
  hover    the runner's hover at 92 and 50 mm: planned or not, and the gripper tilt it needs
  pick     a black rook from the square to the same file's rank 5 (a legal move): plan ok / why, the tilt at the grasp, the placement error
  place    the reverse (rank 5 -> the square)
  T_arm    the whole plan's duration on the real arm (safety.retime's rule), the way home included
  tilt     the gripper's tilt at the grasp and at the release (where the TCP is lowest over each square)
and, as a what-if, the hover tilts with the board moved 20 and 40 mm closer to the arm (and whether rank 8 stays reachable then).
Run from the rig's checkout:  .../ik_py.sh .../rank12_study.py --out DIR [--squares a1,b1] [--whatif no|only]
Parallel parts: start them a few seconds apart (scene.arm_xml rewrites one shared arm XML: two at once can read it half written).
"""
from __future__ import annotations

import argparse
import copy
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402
import chess  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gohome_sweep import real_T  # noqa: E402


def tilt_at(tw, traj, sq, r=0.025):
    """The gripper's tilt where the TCP is lowest within r of the square's centre (the grasp or the release), and that TCP height over the board."""
    xy = np.asarray(tw.w.L.square_xy(sq), float)
    best = None
    for q in traj:
        p = np.asarray(tw.kin.fk(np.asarray(q[:5], float))[0], float)
        if np.linalg.norm(p[:2] - xy) < r and (best is None or p[2] < best[0]):
            best = (p[2], q)
    if best is None:
        return None, None
    return round(abs(float(tw.kin.tilt_yaw_deg(np.asarray(best[1][:5], float))[0])), 1), round((best[0] - tw.w.L.top_at(xy)) * 1000, 1)


def ready_q(tw):
    """The runner plans hovers and moves from the ready pose (Session.go_ready: leave home first). From the folded home pose the planner
    swings the wrist roll and misses h-side hovers and every move (the first run of this study, 04:44, rank12_study_from_home.json)."""
    q_home = np.array(tw.w.home_q[0], float)
    lh = tw.plan_leave_home(q_home, chess.Board(None))
    return np.asarray(lh.traj[-1], float) if lh.ok else q_home


def hover_probe(tw, sq, heights=(0.092, 0.050), q0=None):
    out = {}
    board = chess.Board(None)
    q0 = ready_q(tw) if q0 is None else q0
    for h in heights:
        try:
            p = tw.plan_hover(board, [sq], q0, h, empty=True)
            ok = bool(p.ok)
            tilt = round(float(tw.kin.tilt_yaw_deg(np.asarray(p.traj[-1][:5], float))[0]), 1) if ok else None
            out[f"{int(h * 1000)}mm"] = {"ok": ok, "tilt_deg": tilt, "why": "" if ok else str(p.why)[:100]}
        except Exception as e:  # noqa: BLE001
            out[f"{int(h * 1000)}mm"] = {"ok": False, "why": f"{type(e).__name__}: {e}"[:100]}
    return out


def move(tw, cfg, frm, to, q0):
    board = chess.Board(None)
    board.set_piece_at(chess.parse_square(frm), chess.Piece(chess.ROOK, chess.BLACK))
    board.set_piece_at(chess.parse_square("h4" if frm[0] != "h" else "a4"), chess.Piece(chess.KING, chess.WHITE))      # a white king out of the way
    board.turn = chess.BLACK
    t = time.time()
    try:
        p = tw.plan_move(board, chess.Move.from_uci(frm + to), q0, None)
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "why": f"{type(e).__name__}: {e}"[:140], "plan_s": round(time.time() - t, 1)}
    r = getattr(p, "result", None)
    out = {"ok": bool(p.ok), "why": "" if p.ok else str(p.why)[:140], "plan_s": round(time.time() - t, 1)}
    if len(p.traj) > 1:
        out["tilt_grasp_deg"], out["tcp_grasp_mm"] = tilt_at(tw, p.traj, frm)
        out["tilt_release_deg"], out["tcp_release_mm"] = tilt_at(tw, p.traj, to) if p.ok else (None, None)
        out["T_arm_s"] = round(real_T(p.traj, p.dt, cfg), 1)
    if r is not None and getattr(r, "err_mm", None) is not None:
        out["place_err_mm"] = round(float(r.err_mm), 1)
    w = tw.w                                             # where the twin left the rook (as chaos540.py measures test_camera_plan's pawn)
    pc = next((n for n in w.names if w.where.get(n) == ("sq", to)), None) if p.ok else None
    if pc is not None:
        out["place_err_mm"] = round(float(np.linalg.norm(w.pos(pc)[:2] - np.asarray(w.L.square_xy(to)))) * 1000, 1)
    tries = (getattr(p, "clearance", None) or {}).get("placement_tries")
    if tries:
        out["placement_tries"] = [t_.get("err_mm") for t_ in tries]
    return out


def shifted(bm_d, shift, out):
    """The board model moved shift mm along its ranks toward rank 8, i.e. toward the arm; written to out/board_closer_<shift>.json."""
    d = copy.deepcopy(bm_d)
    ry = np.asarray(d["ranks_dir"], float)
    for k, v in d["corners_mm"].items():
        d["corners_mm"][k] = (np.asarray(v, float) + ry * shift).tolist()
    for key in ("center_mm", "origin_mm"):
        d[key] = (np.asarray(d[key], float) + ry * shift).tolist()
    p = out / f"board_closer_{int(shift)}.json"
    p.write_text(json.dumps(d))
    return p


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--config", default="calib/ik_real_long.json")
    ap.add_argument("--no-moves", action="store_true")
    ap.add_argument("--squares", default=None, help="comma list (default: ranks 1-2); several processes can share the work, one --out each")
    ap.add_argument("--whatif", choices=("yes", "no", "only"), default="yes", help="the board-closer what-if")
    ap.add_argument("--board-shift", type=float, default=0.0, help="mm: run the rows with the board model moved this far toward the arm (the what-if, with moves)")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    cfg = Config.load(a.config)
    bm_d = json.loads(Path(cfg.board_model).read_text())
    tw = Twin(cfg, load_model(str(shifted(bm_d, a.board_shift, out)) if a.board_shift else cfg.board_model))
    squares = a.squares.split(",") if a.squares else [f + r for r in "12" for f in "abcdefgh"]
    if a.whatif == "only":
        squares, a.no_moves = [], True
    q0 = ready_q(tw)
    rows = []
    if not a.no_moves and not a.squares:                # control: the same harness on a mid-board rook move the arm makes every game
        rows.append({"square": "control d4-d6", "pick": move(tw, cfg, "d4", "d6", q0)})
        print("control d4-d6", json.dumps(rows[-1]), flush=True)
    for sq in squares:
        row = {"square": sq, "hover": hover_probe(tw, sq, q0=q0)}
        if not a.no_moves:
            row["pick"] = move(tw, cfg, sq, sq[0] + "5", q0)
            row["place"] = move(tw, cfg, sq[0] + "5", sq, q0)
        rows.append(row)
        print(sq, json.dumps(row), flush=True)
        (out / "rank12_study.json").write_text(json.dumps({"rows": rows}, indent=1))
    # what-if: the board closer to the arm (the model shifted along its ranks toward rank 8, i.e. toward the base)
    whatif = {}
    for shift in ((20.0, 40.0) if a.whatif != "no" else ()):
        tw2 = Twin(cfg, load_model(str(shifted(bm_d, shift, out))))
        res = {sq: hover_probe(tw2, sq, q0=ready_q(tw2)) for sq in ("a1", "d1", "e1", "h1", "a2", "h2", "a8", "d8", "e8", "h8")}
        whatif[f"{int(shift)}mm_closer"] = res
        print(f"board {shift:.0f} mm closer:", json.dumps(res), flush=True)
    (out / "rank12_study.json").write_text(json.dumps({"rows": rows, "board_closer": whatif}, indent=1))


if __name__ == "__main__":
    main()
