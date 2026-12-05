"""The pawn tour (2026-12-05, Jack: "pawn tour"): one pawn alone on the board, carried by the fast mover to every square in turn; after
each place the arm is at rest and the overhead camera measures where the pawn really stands. The landing errors become the arm's aim
(landing.py, calib/landing_<arm>.json). A second tour with the aim on checks it: the target is <= 2 mm on every square.

  run.py tour --execute                 the pawn starts wherever it stands (the only piece the camera sees)
  run.py tour --execute --check         the same with the saved aim on: measures what is left
"""
from __future__ import annotations

import json
import time

import chess
import numpy as np

from .contracts import Stop
from .landing import Landing, landing_path
from .referee import WEAK


def serpentine(start: str) -> list[str]:
    """Every square once, rank by rank (8 to 1, alternating direction: short hops), starting after `start`."""
    order = []
    for k, r in enumerate(range(7, -1, -1)):
        files = range(8) if k % 2 == 0 else range(7, -1, -1)
        order += [chess.square_name(chess.square(f, r)) for f in files]
    i = order.index(start)
    return order[i + 1:] + order[:i]


FEEL_MM = ((5, 0), (-5, 0), (0, 5), (0, -5))      # where the first pick feels next after a miss (mm, board x / y)


def shifted(read, sq, dx, dy, L):
    """`read` with the piece on `sq` moved by (dx, dy) m (the pick then aims there)."""
    from dataclasses import replace
    o = read.get(sq)
    if o is None:
        return read
    xy = np.asarray(o.xy if o.xy is not None else L.square_xy(sq), float) + (dx, dy)
    return {**read, sq: replace(o, xy=(float(xy[0]), float(xy[1])))}


def lone(read, L):
    """(square, Seen) of the one piece on the board, or raise."""
    seen = {sq: o for sq, o in read.items() if o.conf >= WEAK}
    if len(seen) != 1:
        raise Stop(f"the tour needs exactly one piece on the board; the camera sees {len(seen)}: {sorted(seen)}")
    return next(iter(seen.items()))


def run_tour(s, hands, eyes, out=print, check=False, squares=None, log_dir=None):
    L = s.twin.L
    read = eyes.read()
    cur, o = lone(read, L)
    colour = chess.WHITE if o.white else chess.BLACK
    out(f"tour: a {'white' if o.white else 'black'} pawn on {cur}; {'checking the saved aim' if check else 'measuring'}")
    rec = []
    first = True
    for target in (squares or serpentine(cur)):
        b = chess.Board(None)
        b.set_piece_at(chess.parse_square(cur), chess.Piece(chess.PAWN, colour))
        b.turn = colour                                     # the mover's side to move: python-chess then sees no capture
        mv = chess.Move(chess.parse_square(cur), chess.parse_square(target))
        # where to pick it: measuring, the very point the arm was sent to when it put the pawn there (the same error puts the jaw back on
        # it; the camera's measurement would add the error a second time); the first pick, and with the aim on, where the camera sees it
        played = hands.play(b, mv, read if (first or check) else None)
        for dx, dy in (FEEL_MM if first else ()):        # the hand-placed pawn: the arm's error there is not known yet
            if not played.missed:
                break
            out(f"  missed the pawn on {cur}: feeling {dx:+d}, {dy:+d} mm from where the camera sees it")
            played = hands.play(b, mv, shifted(eyes.read(), cur, dx / 1000.0, dy / 1000.0, L))
        first = False
        if played.missed:
            out(f"  missed the pawn on {cur}: looking again")
            read = eyes.read()
            played = hands.play(b, mv, read)
        if not played.done:
            raise Stop(f"{cur} -> {target}: {played.why or 'missed twice'}")
        read = eyes.read()
        try:
            landed, o = lone(read, L)
        except Stop as e:
            raise Stop(f"after {cur} -> {target}: {e}")
        c = np.asarray(L.square_xy(target), float)
        xy = np.asarray(o.xy if o.xy is not None else c, float)
        err = (xy - c) * 1000.0
        rec.append(dict(square=target, landed_on=landed, err_mm=[round(float(v), 2) for v in err], plan_s=round(played.plan_s, 2),
                        motion_s=round(played.motion_s, 2)))
        s.event("tour_place", **rec[-1])
        out(f"  {cur} -> {target}: landed {np.hypot(*err):4.1f} mm off ({err[0]:+.1f}, {err[1]:+.1f}){'' if landed == target else f' ON {landed}'}"
            f"; plan {played.plan_s:.2f} s, motion {played.motion_s:.1f} s")
        cur = landed
    e = np.array([np.hypot(*r["err_mm"]) for r in rec])
    out(f"tour: {len(rec)} places, landing error median {np.median(e):.1f} mm, 90 % {np.percentile(e, 90):.1f} mm, max {e.max():.1f} mm")
    if log_dir is not None:
        (log_dir / ("tour_check.json" if check else "tour.json")).write_text(json.dumps(rec, indent=1) + "\n")
    if not check and s.mode != "dry-run":           # a dry run's pawn lands where it is told: nothing to learn
        Landing.save(landing_path(s.cfg), {r["square"]: r["err_mm"] for r in rec if r["landed_on"] == r["square"]},
                     {"measured": time.strftime("%Y-%m-%d %H:%M"), "how": "pawn tour (real/match/tour.py): landed - commanded, overhead camera",
                      "median_mm": round(float(np.median(e)), 2)})
        out(f"saved the aim to {landing_path(s.cfg)}")
    return rec
