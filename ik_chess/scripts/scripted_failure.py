"""Scripted failure for the FIDE arbiter (issue #88): the first attempt of one move is forced to fail AFTER the piece was grasped
(place raises Fail), then Player.play_with_retries retries. Writes <prefix>.trace.npz and <prefix>_log.json for
`python -m ik_chess.arbiter <prefix>.trace.npz`. With the old retry (simulator state restore) the arbiter reports TELEPORT > 0;
after the #88 fix it must report 0 and the trace must show the retry continuing from the disturbed state.
python scripts/scripted_failure.py --out-prefix /tmp/x [--arm short] [--uci e2e4]"""
import argparse, json, sys
from pathlib import Path
import chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.motion import Fail, Skills
from ik_chess.player import Player
from ik_chess.record import Trace
from ik_chess.world import SimWorld


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-prefix", required=True)
    ap.add_argument("--arm", default="short")
    ap.add_argument("--uci", default="e2e4")
    ap.add_argument("--fail-attempts", type=int, default=1)
    a = ap.parse_args()
    L = layout_for(default_square(a.arm), a.arm, two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=7, arm=a.arm, offset_frac=0.1, knight_tidy=True)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    pl = Player(w, mos, "oracle")
    board = chess.Board()
    pl.reset(board)
    tr = Trace(w, every=4)
    tr.attach_skills(mos)
    for m in mos:
        m.trace = tr
    orig = Skills.place

    def place(self, *args, **kw):
        if pl.attempt < a.fail_attempts:
            raise Fail("place_forced", f"scripted failure on attempt {pl.attempt} (piece in the gripper)")
        return orig(self, *args, **kw)
    Skills.place = place
    mv = chess.Move.from_uci(a.uci)
    tr.caption = f"scripted failure\nMove 1. {board.san(mv)}   (White: w)"
    tr.ply = 1
    mark = tr.mark()
    r, nre = pl.play_with_retries(board, mv, 3, lambda k: tr.truncate(mark))
    tr.hold(20)
    tr.save(a.out_prefix + ".trace.npz")
    json.dump(dict(plies=[dict(ply=1, san=board.san(mv), kind=r.kind, ok=r.ok, retries=nre, phase=r.phase, why=r.why, knocked=r.knocked,
                               adjusts=r.adjusts, timeline=r.timeline, events=r.events)]), open(a.out_prefix + "_log.json", "w"), indent=1, default=float)
    print("ok", r.ok, "retries", nre, "phase", r.phase, r.why, flush=True)


if __name__ == "__main__":
    main()
