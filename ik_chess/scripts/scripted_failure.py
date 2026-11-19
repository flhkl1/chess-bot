"""#88 test: force attempt 0 of a move to FAIL right after the grasp (the piece is in the jaws), then let Player.play_with_retries recover
WITHOUT any simulator restore (drop, home, look, FIDE 7.4) and retry. Saves a trace npz + json for the arbiter's TELEPORT check.
   python scripted_failure.py --out-prefix X [--uci e2e4] [--fen FEN] [--arm long]"""
import argparse, json, sys
from pathlib import Path
import chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Skills, Fail
from ik_chess.player import Player
from ik_chess.record import Trace
from ik_chess.world import SimWorld

ap = argparse.ArgumentParser()
ap.add_argument("--out-prefix", required=True)
ap.add_argument("--uci", default="e2e4")
ap.add_argument("--fen", default=chess.STARTING_FEN)
ap.add_argument("--arm", default="long")
ap.add_argument("--seed", type=int, default=3)
ap.add_argument("--fail-attempts", type=int, default=1)
a = ap.parse_args()
L = layout_for(default_square(a.arm), a.arm, two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=a.seed, arm=a.arm, offset_frac=0.10, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "oracle")
b = chess.Board(a.fen)
pl.reset(b)
tr = Trace(w, every=4)
tr.attach_skills(mos)
for m in mos:
    m.trace = tr
state = {"n": 0}
for mo in mos:
    orig = mo.pick
    def pick(name, c_xy, _o=orig):
        _o(name, c_xy)
        if state["n"] < a.fail_attempts:
            state["n"] += 1
            raise Fail("forced", "scripted failure right after the grasp (piece in the jaws)")
    mo.pick = pick
mv = chess.Move.from_uci(a.uci)
tr.ply = 1
r, nre = pl.play_with_retries(b, mv, 3)
tr.hold(30)
tr.save(a.out_prefix + ".trace.npz")
rec = dict(uci=a.uci, ok=r.ok, phase=r.phase, err_mm=r.err_mm, knocked=r.knocked, first_try_ok=bool(r.ok and nre == 0), eventual_ok_no_restore=bool(r.ok),
           state_restores=0, n_7_4_events=pl.n74, paused=pl.paused, retries=nre, attempts=pl.attempt_log, events=r.events)
json.dump(rec, open(a.out_prefix + ".json", "w"), indent=1, default=float)
print(json.dumps({k: v for k, v in rec.items() if k != "events"}, default=float))
