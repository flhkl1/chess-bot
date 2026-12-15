"""Dry plan (twin only, nothing moves) of a pawn move with the fast mover: grasp height, heading, tilt, opening, planned pinch."""
import sys, json, numpy as np, chess
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
from real import fastmove as FM
mv = sys.argv[1] if len(sys.argv) > 1 else "d4d3"
cfg = Config.load("calib/ik_real_long.json"); tw = Twin(cfg, load_model(cfg.board_model))
b = chess.Board(None); b.set_piece_at(chess.parse_square(mv[:2]), chess.Piece(chess.PAWN, chess.BLACK)); b.turn = chess.BLACK
FM.set_speeds(cfg)
q0 = tw.ready_q()
plan = FM.plan(tw, b, chess.Move.from_uci(mv), np.r_[q0[:5], q0[5] if len(q0) > 5 else 0.3], cfg, cap_s=None)
print("plan ok:", getattr(plan, "ok", None), "why:", getattr(plan, "why", ""))
traj = np.asarray(plan.traj); ck = plan.checkpoints[0]
qg = traj[ck[0]]
p = tw.tcp_of(qg[:5]) * 1000.0
bm = json.load(open(cfg.board_model)); o, n = np.array(bm["origin_mm"]), np.array(bm["normal"])
print(f"grasp: TCP {(p - o) @ n:.1f} mm over the board top; jaw at the close {np.degrees(qg[5]):.1f} deg; planned hold {np.degrees(ck[1]):.1f} deg; label {ck[2]}")
print("grasp joints (deg):", np.round(np.degrees(qg[:5]), 1).tolist())
print("info:", {k: v for k, v in (getattr(plan, "info", None) or {}).items()} if isinstance(getattr(plan, "info", None), dict) else "")
