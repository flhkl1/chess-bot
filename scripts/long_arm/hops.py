"""One piece carried along a list of squares by the match's FastHands (the wrist aim on every pick), the overhead read after each place.
A quick grasp test that, unlike the tour, does not need exactly one clean overhead read and saves no aim.

    scripts/long_arm/ik_py.sh scripts/long_arm/hops.py --start e3 --squares d3,d4,e4,e3 [--piece p] [--execute]
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401

import chess  # noqa: E402
import numpy as np  # noqa: E402

from real.cli import build, common  # noqa: E402
from real.match.eyes import CameraEyes  # noqa: E402
from real.match.hands import FastHands  # noqa: E402

ap = argparse.ArgumentParser()
common(ap)
ap.add_argument("--start", required=True)
ap.add_argument("--squares", required=True)
ap.add_argument("--piece", default="p", help="python-chess symbol of the piece carried (p = black pawn)")
ap.add_argument("--no-look", action="store_true", help="the wrist aim off (open loop, as before 12-05)")
ap.add_argument("--escape", action="store_true", help="first open the jaw where the arm stands (a piece held after an abort is set down) "
                "and back out to rest")
a = ap.parse_args()
s = build(a)
try:
    log = s.rec.dir if s.rec else Path("runs") / f"hops_{time.strftime('%Y%m%d_%H%M%S')}"
    log.mkdir(parents=True, exist_ok=True)
    hands = FastHands(s, wrist_look=not a.no_look)
    if a.escape:
        from real import fastmove as FM
        b0 = chess.Board(None)
        b0.set_piece_at(chess.parse_square(a.start), chess.Piece.from_symbol(a.piece))
        s.execute(FM.escape(s.twin, b0, hands.q_now(), hands.rest_q, ignore=[a.start]))
    eyes = CameraEyes.overhead(s, log / "reads") if s.rig.get("overhead") is not None else None
    piece = chess.Piece.from_symbol(a.piece)
    cur, rows = a.start, []
    for target in a.squares.split(","):
        b = chess.Board(None)
        b.set_piece_at(chess.parse_square(cur), piece)
        b.turn = piece.color
        mv = chess.Move(chess.parse_square(cur), chess.parse_square(target))
        if not hands.at_rest():
            hands.rest(b)
        t0 = time.monotonic()
        played = hands.play(b, mv)
        tries = 1
        if played.missed:
            print(f"  missed on {cur}: once more")
            played = hands.play(b, mv)
            tries = 2
        dt = time.monotonic() - t0
        seen = eyes.read() if eyes is not None else {}
        row = dict(move=mv.uci(), done=played.done, tries=tries, seconds=round(dt, 2), plan_s=round(played.plan_s, 2),
                   motion_s=round(played.motion_s, 2), why=played.why, seen=sorted(seen))
        rows.append(row)
        s.event("hop", **row)
        print(f"HOP {mv.uci()}: {'OK' if played.done else 'FAILED'} in {dt:.1f} s, tries {tries}; overhead sees {sorted(seen)}  {played.why}")
        if not played.done:
            break
        cur = target
    ok = sum(r["done"] and r["tries"] == 1 for r in rows)
    print(f"HOPS: {ok} of {len(rows)} first-try picks; seconds median {np.median([r['seconds'] for r in rows]):.1f}")
    (log / "hops.json").write_text(json.dumps(rows, indent=1) + "\n")
finally:
    s.close()
