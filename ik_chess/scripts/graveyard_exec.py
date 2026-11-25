"""Executed captures with the SLIDING graveyard (candidate slots, user 2026-11-25; PR #315, #324): the robot picks the captured piece at the station, carries it over the carriage plate, slides to the slot, places it, rests, slides back, then makes the move.
python graveyard_exec.py BOARD CASE   CASE = first (exd5 in the opening-like position, 1st capture) | n_prior K (the robot has already captured K pieces, one more capture; K=14 is the 15th capture) | full (every slot full: must refuse cleanly)
Prints GX json: ok, phase, victim slot error, slot index, slide log (distance, times, piece offset change in the jaws), knocked pieces, wall time."""
import sys, json, time, gc, importlib.util as u
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2]); sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail
from ik_chess.player import Player
from ik_chess.world import SimWorld
import mujoco
bi, case = int(sys.argv[1]), sys.argv[2]
K = int(sys.argv[3]) if len(sys.argv) > 3 else 0
R.apply_final(R.J)
L, bd = R.rb.build(R.J, bi, None, graveyard=True)
nslots = len(L.graveyard_slots)
# a position where white (the robot) captures a black pawn on d5 with its e4 pawn; black keeps king + pawn d5 + (14 - K) other pieces in a fixed order
others = ["q", "r", "r", "b", "b", "n", "n", "p", "p", "p", "p", "p", "p", "p"]       # 14 non-king, non-d5-pawn black pieces
kept = others[:max(0, 14 - K)] if case != "first" else others
sqs_black = ["d8", "a8", "h8", "c8", "f8", "b8", "g8", "a7", "b7", "c7", "e7", "f7", "g7", "h7"]
b = chess.Board(None)
b.set_piece_at(chess.E1, chess.Piece(chess.KING, chess.WHITE)); b.set_piece_at(chess.E4, chess.Piece(chess.PAWN, chess.WHITE)); b.set_piece_at(chess.E8, chess.Piece(chess.KING, chess.BLACK)); b.set_piece_at(chess.D5, chess.Piece(chess.PAWN, chess.BLACK))
for pc, sq in zip(kept, sqs_black):
    b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PIECE_SYMBOLS.index(pc), chess.BLACK))
b.turn = chess.WHITE
if case == "full":
    K = 14
w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
w.setup(b); w.reset_arms(); w.set_rail(0, -0.170)
mo = Skills(w, 0, log=lambda *a: None)
mo.clear_search = True
pl = Player(w, mo, "oracle"); pl.reset(b)
if case == "full":
    w.tray_next[0] = nslots           # every slot taken (set AFTER Player.reset, which re-runs setup): the capture must be refused cleanly
t0 = time.time()
mv = chess.Move.from_uci("e4d5")
row = dict(board=bi, case=case, prior_captures=K, slots_in_layout=nslots, next_slot=int(w.tray_next[0]))
try:
    r = pl.play(b, mv)
    row.update(ok=bool(r.ok), phase=r.phase, why=str(r.why)[:200], err_mm=round(float(r.err_mm), 1), knocked=[str(k) for k in r.knocked])
except Exception as e:      # noqa: BLE001
    row.update(ok=False, phase="exception", why=repr(e)[:240])
row["slide_log"] = mo.slide_log
if mo.slide_log:
    vic = next((n for n in w.names if w.where.get(n, (None,))[0] == "tray" and w.where[n][2] == row["next_slot"]), None)
    if vic:
        slot = w.L.tray_slot(0, row["next_slot"])[:2]
        row["victim_slot_err_mm"] = round(float(np.linalg.norm(w.pos(vic)[:2] - slot) * 1000), 1); row["victim_tilt_deg"] = round(float(w.tilt_deg(vic)), 1)
row["carriage_x_end_mm"] = round(float(w.d.qpos[w.meta["robots"][0]["rail"]["qadr"]]) * 1000, 1) if w.meta["robots"][0].get("rail") else None
row["wall_s"] = round(time.time() - t0)
print("GX", json.dumps(row), flush=True)
