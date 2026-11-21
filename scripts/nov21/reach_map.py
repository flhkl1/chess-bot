"""Which squares can the arm put a piece on? Plans `<from> -> s` for every square s on the twin (pick at `from`, place
at s, back to the parking pose) and checks the whole plan against the safety limits. Prints an 8x8 map (rank 8 = the
robot's side at the bottom when the robot plays black). usage: reach_map.py [piece] [from]   e.g. reach_map.py queen d5"""
import sys
import time

import chess
import numpy as np

sys.path.insert(0, "ik_chess"); sys.path.insert(0, "src/robot")
from real.config import Config  # noqa: E402
from real.driver import Units  # noqa: E402
from real.twin import Twin  # noqa: E402
from real.safety import Limits, validate_trajectory, retime  # noqa: E402
from board_geometry import load_board_model  # noqa: E402
from ik_chess import arm as A  # noqa: E402

piece = sys.argv[1] if len(sys.argv) > 1 else "queen"
frm = sys.argv[2] if len(sys.argv) > 2 else "d5"
pt = {"pawn": chess.PAWN, "knight": chess.KNIGHT, "bishop": chess.BISHOP, "rook": chess.ROOK, "queen": chess.QUEEN,
      "king": chess.KING}[piece]
cfg = Config.load(None); u = Units.from_config(cfg)
tw = Twin(cfg, load_board_model(cfg.board_model), hw_limits=u.joint_limits_rad())
lim = Limits.from_config(cfg, tw.jlo, tw.jhi, keep_inside=A.HOME_Q); H = A.HOME_Q.copy()
res = {}
for s in chess.SQUARE_NAMES:
    if s == frm:
        continue
    b = chess.Board(None); b.set_piece_at(chess.parse_square(frm), chess.Piece(pt, chess.WHITE))
    t0 = time.time()
    p = tw.plan_move(b, chess.Move(chess.parse_square(frm), chess.parse_square(s)), H, clock=False)
    if p.ok:
        r, sc = retime(p, lim, 0.25)
        bad = validate_trajectory(r.traj, r.dt, lim, tw.tcp_of, sc, start_q=H)
        res[s] = "ok" if not bad else "unsafe"
        why = bad or ""
    else:
        res[s], why = "no", p.why
    d = np.linalg.norm(tw.L.square_xy(s)) * 1000
    print(f"{frm}->{s}: {res[s]:6s} {d:5.0f} mm from the base  ({time.time() - t0:.0f} s) {why}", flush=True)
print(f"\n{piece} from {frm}: O = place OK, x = no IK / plan, ! = plan fails the safety check")
for r in "12345678":
    print(r, " ".join({"ok": "O", "no": "x", "unsafe": "!"}.get(res.get(f + r), ".") for f in "abcdefgh"))
print("  a b c d e f g h")
