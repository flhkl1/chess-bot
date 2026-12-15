"""Fast-path coverage of a recorded game (fastmove.py): every ply planned in the twin from where the previous one ended (the ready pose after a
failure), with the timing; nothing moves. Usage: scripts/long_arm/ik_py.sh scripts/long_arm/fast_cover.py <game index> [budget s]"""
import sys, time, json
sys.path.insert(0, "ik_chess"); sys.path.insert(0, "src/robot")
from real import paths  # noqa
import numpy as np, chess
from real.config import Config
from real.boardlayout import load_model
from real.twin import Twin
import real.fastmove as FM
if len(sys.argv) > 2:
    FM.PLAN_BUDGET_S = float(sys.argv[2])
cfg = Config.load("calib/ik_real_long.json")
bm = load_model(cfg.board_model)
tw = Twin(cfg, bm)
g = [json.loads(l) for l in open("ik_chess/games/world_championships.jsonl")][int(sys.argv[1]) if len(sys.argv) > 1 else 0]
board = chess.Board()
q = np.asarray(tw.ready_q(), float)
taken, ok, fails, tot = [], 0, [], []
for ply, u in enumerate(g["uci"]):
    mv = chess.Move.from_uci(u)
    tw.w.capture_order = list(taken)
    t0 = time.time()
    try:
        p = FM.plan(tw, board, mv, q, cfg, cap_plan_time=False)
        q = p.traj[-1]
        ok += 1
        tot.append(p.plan_s + p.duration_s)
        tag = f"ok {p.plan_s:.2f}+{p.duration_s:.1f} s"
    except Exception as e:
        fails.append((ply, board.san(mv), str(e)[:160]))
        q = np.asarray(tw.ready_q(), float)
        tag = "FAIL " + str(e)[:110]
    print(f"{ply:3d} {board.san(mv):7s} {tag}", flush=True)
    if board.is_capture(mv):
        pc = board.piece_at(mv.to_square) if not board.is_en_passant(mv) else board.piece_at(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
        taken.append((pc.color == chess.WHITE, pc.symbol().upper()))
    board.push(mv)
print(f"fast plans: {ok} of {len(g['uci'])}; total s per move: median {np.median(tot):.1f}, max {max(tot):.1f}")
