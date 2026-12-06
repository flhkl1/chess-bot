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


def _pawn_board(sq, colour=chess.BLACK):
    b = chess.Board(None)
    b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PAWN, colour))
    b.turn = colour                                         # the mover's side to move: python-chess then sees no capture
    return b


def teach(s, hands, sq, out=print, others=None):
    """The arm lowers its open jaws to where it would grasp a pawn on `sq` and stops there, holding (2026-12-05: the first tour's blind
    pick at e5 missed by more than the 14 mm jaw opening). The human sets the pawn between the jaws; `run_tour(taught=True)` then picks
    it from that very spot first, and every later pick goes back to where the arm itself put the pawn."""
    from .. import fastmove as FM
    from ..twin import Plan
    b = _pawn_board(sq)
    for o_sq, o in (others or {}).items():                  # what the camera sees on the board: the planner keeps clear of it
        if o_sq != sq:
            b.set_piece_at(chess.parse_square(o_sq), chess.Piece(chess.PAWN, chess.WHITE if o.white else chess.BLACK))
    hands.rest(b)
    to = next(chess.square_name(t) for t in chess.SQUARES if chess.square_distance(t, chess.parse_square(sq)) == 1 and b.piece_at(t) is None)
    full = FM.plan(s.twin, b, chess.Move(chess.parse_square(sq), chess.parse_square(to)), hands.q_now(), s.cfg, q_end=hands.rest_q,
                   cap_s=None)
    i = full.checkpoints[0][0]                               # the grasp check, at the end of the hold: back over the hold and the close
    g = np.asarray(full.traj)[:, 5]
    while i > 0 and abs(g[i - 1] - g[i]) < 1e-9:
        i -= 1
    while i > 0 and g[i - 1] > g[i] + 1e-9:
        i -= 1
    s.execute(Plan(f"teach {sq}", np.asarray(full.traj)[:i + 1], full.dt, checkpoints=[], kinds=list(full.kinds[:i + 1])))
    out(f"teach: the jaws are open where the arm grasps a pawn on {sq} (the arm holds there, torque on). Set the black pawn on the "
        "board between the two jaws, centred, without touching the arm; then run the tour with --start " + sq)


def run_tour(s, hands, eyes, out=print, check=False, squares=None, log_dir=None, taught=None, first_aim=None):
    """taught: the square where the human set the pawn between the open jaws (teach()): the arm backs out of it first.
    first_aim: a Landing (an earlier, maybe partial, tour) for the first pick only, of a pawn the human put down: the camera sees where it
    stands, the arm's own error there is the landing error (tour 2026-12-05 c5: a hand-placed pawn missed at the camera's position and
    at +-5 mm around it; the arm lands ~11 mm off there)."""
    from .. import fastmove as FM
    L = s.twin.L
    if taught is not None and not hands.at_rest():
        if FM._far(s.twin, hands.q_now()):                 # already up and away (an earlier run went back to rest): just to rest
            hands.rest(_pawn_board(taught))
        else:                                              # still at the taught grasp: out of it first, the pawn left where it stands
            s.execute(FM.escape(s.twin, _pawn_board(taught), hands.q_now(), hands.rest_q, ignore=[taught]))
    read = eyes.read()
    cur, o = lone(read, L)
    if taught is not None and cur != taught:
        raise Stop(f"the camera sees the pawn on {cur}, not on {taught} where it was taught")
    colour = chess.WHITE if o.white else chess.BLACK
    out(f"tour: a {'white' if o.white else 'black'} pawn on {cur}; {'checking the saved aim' if check else 'measuring'}")
    learned = {}                     # square -> landing error (m) measured on this tour

    def aimed(rd):
        """rd with the pawn moved to where the arm must go to grasp it: the camera's position through the landing map so far (the earlier
        map, this tour's own places over it). 2026-12-05: going back to the very point the arm put the pawn missed at b4 (twice), and the
        hand-placed c5 pawn missed at the camera's position and +-5 mm around it; the landing errors are steady (-9..-12 mm in y)."""
        err = dict(first_aim.err) if first_aim is not None else {}
        err.update(learned)
        o_ = rd.get(cur)
        if check or not err or o_ is None or o_.xy is None:
            return rd
        xy = np.asarray(o_.xy, float)
        d = Landing(err, L).aim(xy) - xy
        return shifted(rd, cur, float(d[0]), float(d[1]), L)
    rec = []
    first = True
    for target in (squares or serpentine(cur)):
        b = _pawn_board(cur, colour)
        mv = chess.Move(chess.parse_square(cur), chess.parse_square(target))
        # where to pick it: a taught pawn at the very point the jaws were (the arm's repeatability); else where the camera sees it, aimed
        # through the landing map so far (with the aim on, FastHands aims it itself)
        played = hands.play(b, mv, None if (first and taught is not None) else aimed(read))
        for dx, dy in (FEEL_MM if first else ()):        # a hand-placed pawn (even a taught one may have been touched since)
            if not played.missed:
                break
            out(f"  missed the pawn on {cur}: feeling {dx:+d}, {dy:+d} mm from where the camera sees it")
            played = hands.play(b, mv, shifted(aimed(eyes.read()), cur, dx / 1000.0, dy / 1000.0, L))
        first = False
        if played.missed:
            out(f"  missed the pawn on {cur}: looking again")
            read = eyes.read()
            played = hands.play(b, mv, aimed(read))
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
        if landed == target:
            learned[target] = err / 1000.0
        out(f"  {cur} -> {target}: landed {np.hypot(*err):4.1f} mm off ({err[0]:+.1f}, {err[1]:+.1f}){'' if landed == target else f' ON {landed}'}"
            f"; plan {played.plan_s:.2f} s, motion {played.motion_s:.1f} s")
        cur = landed
    e = np.array([np.hypot(*r["err_mm"]) for r in rec])
    out(f"tour: {len(rec)} places, landing error median {np.median(e):.1f} mm, 90 % {np.percentile(e, 90):.1f} mm, max {e.max():.1f} mm")
    if log_dir is not None:
        (log_dir / ("tour_check.json" if check else "tour.json")).write_text(json.dumps(rec, indent=1) + "\n")
    if not check and s.mode != "dry-run" and squares is None:      # a dry run's pawn lands where it is told; a short test is not a map
        Landing.save(landing_path(s.cfg), {r["square"]: r["err_mm"] for r in rec if r["landed_on"] == r["square"]},
                     {"measured": time.strftime("%Y-%m-%d %H:%M"), "how": "pawn tour (real/match/tour.py): landed - commanded, overhead camera",
                      "median_mm": round(float(np.median(e)), 2)})
        out(f"saved the aim to {landing_path(s.cfg)}")
    return rec
