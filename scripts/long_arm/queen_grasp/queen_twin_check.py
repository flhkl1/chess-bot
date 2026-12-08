"""Do queen moves still plan with the long rig's measured queen/king profiles and the centre-of-mass rule? Twin only (nothing moves).
Per move: plan ok / why, the queen's grasp height and how far above its centre of mass, the twin's placement error, the tilt at the grasp
and the release, and the time on the real arm. Run from a checkout:  ik_py.sh scripts/long_arm/queen_grasp/queen_twin_check.py CONFIG OUT.json [label]"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "scripts" / "long_arm" / "overnight"))
from real import paths  # noqa: E402,F401
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402
import chess  # noqa: E402
from rank12_study import ready_q, tilt_at  # noqa: E402
from gohome_sweep import real_T  # noqa: E402

LONE = ["d1d3", "d1a4", "d1h5", "e5g7", "e5e4", "d8d5", "d8a5", "a1a3", "h1h3", "a8a6", "h8h6", "b2b4", "g2g4", "c7c5", "f7f5", "d4d6", "e4b7", "a5h5"]
GAME = [("rnbqkb1r/ppp1pppp/5n2/8/2pP4/5N2/PP2PPPP/RNBQKB1R w KQkq - 2 4", "d1a4"),          # the 12-07 17:55 miss (Qa4+)
        ("rnbqkbnr/ppp2ppp/8/3pp3/3PP3/8/PPP2PPP/RNBQKBNR w KQkq - 0 3", "d1h5"),
        ("rnbqkbnr/ppp2ppp/8/3pp3/3PP3/8/PPP2PPP/RNBQKBNR b KQkq - 0 3", "d8h4"),
        ("rnbqkb1r/pppp1ppp/5n2/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R w KQkq - 2 3", "d1e2")]


def run(tw, cfg, board, mv, q0):
    t = time.time()
    try:
        p = tw.plan_move(board, chess.Move.from_uci(mv), q0, None)
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "why": f"{type(e).__name__}: {e}"[:160], "plan_s": round(time.time() - t, 1)}
    out = {"ok": bool(p.ok), "why": "" if p.ok else str(p.why)[:160], "plan_s": round(time.time() - t, 1)}
    if len(p.traj) > 1:
        out["tilt_grasp_deg"], out["tcp_grasp_mm"] = tilt_at(tw, p.traj, mv[:2])
        out["tilt_release_deg"], out["tcp_release_mm"] = tilt_at(tw, p.traj, mv[2:4]) if p.ok else (None, None)
        out["T_arm_s"] = round(real_T(p.traj, p.dt, cfg), 1)
    w = tw.w
    pc = next((n for n in w.names if w.where.get(n) == ("sq", mv[2:4])), None) if p.ok else None
    if pc is not None:
        out["place_err_mm"] = round(float(np.linalg.norm(w.pos(pc)[:2] - np.asarray(w.L.square_xy(mv[2:4])))) * 1000, 1)
    return out


def main():
    cfg = Config.load(sys.argv[1])
    out_path = Path(sys.argv[2])
    tw = Twin(cfg, load_model(cfg.board_model))
    rep = {t: dict(height_mm=round(r["height_m"] * 1000, 1), com_mm=round(r.get("com_m", float("nan")) * 1000, 1), ok=bool(r["ok"])) for t, r in tw.grasp_report.items()}
    res = {"label": sys.argv[3] if len(sys.argv) > 3 else "", "profiles": cfg.setup.get("piece_profiles"), "min_above_com_mm": cfg.setup.get("grasp_min_above_com_mm"),
           "grasp": rep, "line": tw.grasp_heights_line, "tallest_mm": round(tw.w.L.tallest * 1000, 1), "moves": {}}
    print(tw.grasp_heights_line, "tallest", res["tallest_mm"], flush=True)
    q0 = ready_q(tw)
    for mv in LONE:
        board = chess.Board(None)
        board.set_piece_at(chess.parse_square(mv[:2]), chess.Piece(chess.QUEEN, chess.BLACK))
        board.set_piece_at(chess.parse_square("h4" if mv[:2] != "h4" and mv[2:] != "h4" and "h" not in (mv[0], mv[2]) else "a3"), chess.Piece(chess.KING, chess.WHITE))
        board.turn = chess.BLACK
        res["moves"][mv] = run(tw, cfg, board, mv, q0)
        print(mv, res["moves"][mv], flush=True)
        out_path.write_text(json.dumps(res, indent=1))
    for fen, mv in GAME:
        res["moves"]["game " + mv] = run(tw, cfg, chess.Board(fen), mv, q0)
        print("game", mv, res["moves"]["game " + mv], flush=True)
        out_path.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
