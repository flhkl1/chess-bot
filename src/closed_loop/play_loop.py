"""A whole game with the wrist closed loop. NOT run on the arm (written 2026-12-08; twin only, see README "A whole game").

Every piece the arm moves is found by the wrist camera before the grasp and set down by the board's own lattice (run_real.hop, the
loop of `pick`). The game around it is the runner's, as in Jack's scripts/long_arm/overnight/play_game.py: a recorded game, the
person plays White by hand with --human-white, the overhead camera reads the board after every move, and a pause on stdin whenever
something is off. Run from a checkout of the long-arm runner, like run_real.py:

  python src/closed_loop/play_loop.py dry  --config calib/ik_real_long.json --ideal --game "WorldChamp1963#22" --human-white
      no hardware: the whole game on the runner's twin, every look agreeing with forward kinematics. It says which moves the loop
      makes and which it hands to the runner's planner, and checks every plan the arm would be asked for.
  python src/closed_loop/play_loop.py play --config calib/ik_real_long.json --execute --i-am-at-the-robot \\
        --game "WorldChamp1963#22" --human-white [--from-ply N] [--max-plies N]
      REAL ARM. Someone at the robot, hand near the power switch.
  ... --fen FEN --moves e7e5,g8f6 instead of --game: the arm makes each listed move in turn (any piece, any colour).
  ... --engine stockfish --engine-both: self-play. Stockfish picks the moves of both colours and the arm makes them all; nobody moves a
      piece. On the rig: play_white.sh NAME FEN --engine-both. A promotion, or a move that fails every try, still asks for a hand.

What the loop does itself: a plain move; a capture (the taken piece first, onto the runner's next free table slot, then the mover);
en passant; castling (king, then rook). A promotion is the person's.
What goes to the runner's open-loop planner (Session.robot_move, the same call play_game.py makes): a move the loop stops on BEFORE
its jaw has closed (no board pose at the hover, no piece seen there, no jaw heading that clears the neighbours, a square too near
the base for level jaws), and every move that touches a square of --open-loop.
A stop with the piece in the jaw is the person's: the arm lifts and waits; take hold of the piece, Enter opens the jaw.

Answers on stdin, as in play_game.py: Enter = done / made by hand, r = try the move again with the arm, q = stop the game.
"""
import argparse
import json
import os
import re
import sys
import time
from pathlib import Path

T_IMPORT = time.time()      # this process's start (the stop file's leftover test, when run_game.sh gave no CL_LAUNCH_T)

import numpy as np

import run_real as RR
import tray_ledger as TL
from perceive import inv

# The 42 mm board's wooden set. mm: the piece's height, the TCP height of the grasp, the radius there, the widest radius under the
# pads (8 mm below to 6 mm above the grasp); deg: the jaw's closing command (about 4 deg under where the jaw stops on the piece).
# Only the pawn's row has run on the arm with this loop (2026-12-06, 14 of 14 held). Rook, knight, bishop: the grasp heights the
# runner's open-loop test of 12-07 held them at; their heights are the larger of two estimates (the runner still has the plastic
# set's 33 / 40 / 36 mm). Queen and king: measured by the runner's overhead camera on 12-07 (calib/piece_profiles_long.json), and
# the grasp heights its planner held them at that night (above the centre of mass: gripped lower the queen swung in the jaws).
PIECES = {
    "pawn":   dict(h=42, g=16,   r=6,   pad=7,    close=-7),
    "rook":   dict(h=48, g=20,   r=6.5, pad=9,    close=-6, close_mm=2.0),
    "knight": dict(h=53, g=17.5, r=9.5, pad=12.5, close=-2, close_mm=1.0),
    "bishop": dict(h=62, g=22.5, r=6.5, pad=9,    close=-6, close_mm=2.0),
    "queen":  dict(h=81, g=52.5, r=6.9, pad=9.2,  close=-3, close_mm=2.0),
    "king":   dict(h=73, g=55,   r=8.0, pad=8.8,  close=-3, close_mm=2.0),
}
# close_mm (optional, 2026-12-17): the fixed pad's stand-off from the piece at the close. Without it the command line's --close_margin_mm
# (play_loop: 9, the plunge's own stand-off) is used and step-in is OFF: the moving jaw then pushes the piece the whole 9 mm, which tips a
# tall piece held at a thin neck. Under 9 the controller steps the pad in to close_mm before it closes (WristServo.step_in).
# Per type from the soft-servo twin (push1217): rook, bishop, queen, king 2 mm, knight 1 mm; the pawn stays at 9 (step-in no better: early contact).
HELD = ("closed", "lifted", "carry", "place")


def piece_table(pieces_json=None, open_deg=18.0):
    """PIECES with the rows the --pieces JSON replaces key by key -> (table in mm, P per type in m as RR.hop takes it). A row's optional
    `close_mm` (2026-12-17) is the fixed pad's stand-off at the close for that type (None: the command line's --close_margin_mm)."""
    table = {k: dict(v) for k, v in PIECES.items()}
    if pieces_json:
        for k, v in json.load(open(pieces_json)).items():
            table[k].update(v)
    P = {k: dict(h=v["h"] / 1000, z_g=v["g"] / 1000, r_g=v["r"] / 1000, r_pad=v["pad"] / 1000, open_deg=open_deg, close_deg=float(v["close"]),
                 close_mm=None if v.get("close_mm") is None else float(v["close_mm"]))
         for k, v in table.items()}
    return table, P


class RetryAbort(Exception):
    """2026-12-10 (user: "please for any move that fails from now on. just auto retry after going back to home"): a hop that stopped
    without raising (no piece seen from the hover, the grasp missed, a loop limit with the piece in the jaw) goes up as this, and
    engine_game goes home and tries the move again (from the hop that stopped; a piece still in the jaw is carried on). Its name
    holds 'Abort', so it is retried and hard_stop() says no."""


class PositionFixed(Exception):
    """USER 2026-12-16 ("When the robot fails to grasp a piece, it should re-evaluate the global board positioning first"): the
    board cameras, read again after a missed grasp, showed that the person's last move was another one. engine_game has corrected
    the board and the record; the arm's move is not made and the engine thinks again."""


class Misplaced(str):
    """watch_service's answer when the arm's piece is read on a square next to its destination: that square's name."""


class NotMade(str):
    """watch_service's answer when, after the arm's move, the board cameras keep reading the position before it ('nothing moved')
    on frames taken with the arm at home (CL_NOTMADE_S seconds, 3 fresh reads in a row): the piece is back on its square, or never
    left it. The value says why."""


class MoveNotMade(Exception):
    """USER 2026-12-16 (game1216n, Kg3: the king dropped out of the jaw back onto h2 and the game waited 20 min to see Kg3): auto_confirm's
    answer to NotMade. engine_game does not push the move: the engine thinks again from the board as it stands and the arm makes its
    move (CL_NOTMADE_TRIES times a position; after that the old wait, said out loud)."""


def frames_since(st, t, max_age=8.0):
    """The board-state service's read `st` (state.json) was made from camera frames all captured at or after time t. st["t"]: when
    the read began; st["ages"]: {camera: seconds from each frame's capture to then}; frames older than max_age (the service's MAX_AGE)
    were not used. Frames reach the service once a second, so a read can start well after the frames it uses were taken."""
    ages = [float(v) for v in (st.get("ages") or {}).values() if v is not None and float(v) <= max_age]
    return bool(ages) and float(st.get("t", 0)) - max(ages) >= t


def start_verdict(fused, fen, person_to_move=False, conf=0.5, max_extra=1, max_missing=3):
    """Does a fused board read (state.json "fused": square -> (letter, score, ...)) show the game's position `fen`? 2026-12-16
    (game1216m: the user said "I'm ready" while the board still held the old game; the arm went for a knight on g1 that was not
    there). With person_to_move, the position after one of the person's legal moves counts too (they may have moved already).
    A piece read with score >= conf where the position has none, or one of the other color, is 'extra' (a type swap within one
    color is not: the wooden pieces are often read as each other); a piece of the position with no read on its square is
    'missing' (the cameras can miss one or two). -> ("match" | "mismatch", the person's move that fits best or None,
    extra [(square, read, expected or None)], missing [(square, expected)]); "mismatch": more than max_extra extra or more than
    max_missing missing."""
    import chess
    b = chess.Board(fen)
    cands = [(None, b)]
    if person_to_move:
        for mv in b.legal_moves:
            if mv.promotion in (None, chess.QUEEN):
                b2 = b.copy(stack=False)
                b2.push(mv)
                cands.append((mv.uci(), b2))
    best = None
    for uci, bb in cands:
        exp = {chess.square_name(q): pc.symbol() for q, pc in bb.piece_map().items()}
        extra = sorted((q, v[0], exp.get(q)) for q, v in fused.items()
                       if v[1] >= conf and (exp.get(q) is None or exp[q].isupper() != v[0].isupper()))
        missing = sorted((q, e) for q, e in exp.items() if q not in fused)
        key = (len(extra) + 0.5 * len(missing), uci is not None)
        if best is None or key < best[0]:
            best = (key, uci, extra, missing)
    _, uci, extra, missing = best
    return ("match" if len(extra) <= max_extra and len(missing) <= max_missing else "mismatch"), uci, extra, missing


def person_side(engine_both, human_white):
    """The color a person moves in an engine game (chess.WHITE / chess.BLACK), or None: the arm makes both sides' moves (--engine-both)."""
    return None if engine_both else bool(human_white)


def home_kw(go_home, stop_when):
    """The keyword arguments for Session.go_home: stop_when only when there is one and this checkout's runner takes it. The rig's runner
    does; ik_chess in this repo does not yet (every arm move then ended in a TypeError after the release): it drives the whole way home."""
    import inspect
    if stop_when is None or "stop_when" not in inspect.signature(go_home).parameters:
        return {}
    return dict(stop_when=stop_when)


def over(board, claim_draws):
    """The game's outcome, or None while it goes on. claim_draws (--engine-both): threefold repetition and the 50-move rule end it too;
    nobody sits there to claim them, and two engines may shuffle until the automatic fivefold / 75-move draw."""
    return board.outcome(claim_draw=claim_draws)


def start_words(extra, missing):
    """start_verdict's differences in words."""
    return "; ".join([f"{q}: read {r}, the game has {e or 'nothing'} there" for q, r, e in extra]
                     + [f"{q}: its {e} not seen" for q, e in missing]) or "none"


def misplaced_square(fused, b, want, cost, expected, margin=1.0):
    """USER 2026-12-16 at the rig (game1216j: the queen was set down between e2 and f2, both board cameras read it on f2, the wrist's
    look after the release found nothing, and the game said "still waiting to see queen e2" for 20 min): "detect scenarios like this and
    correct it". The position after the arm's move `want`, but with its piece on a square z next to the destination, explains the read
    `fused` ({square: (letter, score, ...)}) better by `margin` or more than the position after `want` AND than nothing moved.
    cost / expected: board_state.disagreement / expected_map. -> (z, cost with the piece on z, cost after want) or None."""
    import chess
    read = {q: (v[0], min(1.0, v[1])) for q, v in fused.items()}
    after = b.copy(stack=False)
    after.push(want)
    pc = after.piece_at(want.to_square)
    c_after, c_still = cost(read, expected(after.fen())), cost(read, expected(b.fen()))
    best = None
    for z in chess.SQUARES:
        if chess.square_distance(z, want.to_square) != 1 or after.piece_at(z) is not None:
            continue
        bz = after.copy(stack=False)
        bz.remove_piece_at(want.to_square)
        bz.set_piece_at(z, pc)
        c = cost(read, expected(bz.fen()))
        if best is None or c < best[1]:
            best = (chess.square_name(z), c)
    if best is not None and best[1] <= min(c_after, c_still) - margin:
        return best[0], round(best[1], 2), round(c_after, 2)
    return None


def misread_last_move(b, reads, rank, margin=1.0):
    """The person's last move in `b` (the arm to move) against fresh board-camera reads ({square: (letter, conf, votes)} each, the
    arm at home). rank(fused, fen) -> [(cost, uci or None, fen)] (board_state.rank_positions). -> (the uci of the move from the
    position before it that explains EVERY read better than the recorded move by `margin` or more, with a piece of the mover's
    color read on its destination in every read (watch_service's rule: what is missing from a read decides nothing); else None;
    a line for the log)."""
    if not b.move_stack:
        return None, "no move of the person's in this run to check (the game started from its FEN)"
    b0 = b.copy()
    pm = b0.pop().uci()
    per = []
    for fused in reads:
        costs = {m: c for c, m, _ in rank(fused, b0.fen()) if m is not None}
        if pm not in costs:
            return None, f"the recorded {pm} is not among the moves scored"
        per.append(costs)

    def seen_there(m):
        return all((f.get(m[2:4]) or ("",))[0] != "" and f[m[2:4]][0].isupper() == bool(b0.turn) for f in reads)

    line = f"{len(reads)} reads: the recorded {pm} costs {[round(c[pm], 2) for c in per]}"
    cands = [m for m in per[0] if m != pm and seen_there(m)]
    if not cands:
        return None, line + "; no other move has the mover's piece read on its destination"
    best = min(cands, key=lambda m: sum(c[m] for c in per))
    line += f", the best other fit {best} {[round(c[best], 2) for c in per]}"
    if min(c[pm] - c[best] for c in per) < margin:
        return None, line + f" (not {margin:g} better on every read)"
    return best, line


def piece_seen_near(reads, letter, sq, empty, find_sq=1.5, agree_sq=0.3):
    """2026-12-16 (user at the rig, game1216l: the missed grasps of Rd8 pushed the rook of d2 20 mm toward c2, then onto c2, and every
    try hovered over d2's center again; "it needs to find the rook and its position"): where the board cameras see the piece of `sq`
    after a missed grasp. reads: fresh board-state reads ({square: (letter, score, votes, uv)} each, board_reads), uv = where the base
    stands in squares from a1's outer corner (board_state.on_squares; None without one). Per read: the base nearest sq's center with
    the piece's `letter` (FEN case), within find_sq squares, on sq itself or on a square in `empty` (no piece there in the game: a read
    on another piece's square is that piece). -> (u, v), the median over the reads, when 2 or more of them put it within agree_sq
    squares of that median; else None."""
    c0 = np.array(["abcdefgh".index(sq[0]) + 0.5, int(sq[1]) - 0.5])
    got = []
    for rd in reads:
        best = None
        for q, v in rd.items():
            uv = v[3] if len(v) > 3 else None
            if v[0] != letter or uv is None or not (q == sq or q in empty):
                continue
            d = float(np.hypot(*(np.asarray(uv, float) - c0)))
            if d <= find_sq and (best is None or d < best[0]):
                best = (d, np.asarray(uv, float))
        if best is not None:
            got.append(best[1])
    if len(got) < 2:
        return None
    med = np.median(np.asarray(got), axis=0)
    if sum(float(np.hypot(*(g - med))) <= agree_sq for g in got) < 2:
        return None
    return float(med[0]), float(med[1])


def uv_to_board(uv, s, hinge=0.0):
    """A board-camera position (squares from a1's outer corner) -> the board frame B (m), through the square it falls on, so a folding
    board's hinge gap moves it as run_real.square_xy moves that square's center."""
    f, r = min(7, max(0, int(np.floor(uv[0])))), min(7, max(0, int(np.floor(uv[1]))))
    return RR.square_xy("abcdefgh"[f] + str(r + 1), s, hinge) + (np.asarray(uv, float) - (f + 0.5, r + 0.5)) * s


def prior_after_miss(hop, reads, s, hinge=0.0, find_sq=1.5):
    """After a missed grasp, the board agreeing with the game (recheck_after_miss): where the next try of hop = (board, square, to)
    looks for its piece, from fresh board-camera reads (piece_seen_near). -> (xy in the board frame B (m), or None: the square's
    center as before; a line for the log)."""
    import chess
    bb, x, _ = hop
    pc = bb.piece_at(chess.parse_square(x))
    if pc is None:
        return None, f"no piece on {x} in the game"
    empty = {chess.square_name(q) for q in chess.SQUARES if bb.piece_at(q) is None}
    uv = piece_seen_near(reads, pc.symbol(), x, empty, find_sq=find_sq)
    if uv is None:
        return None, (f"the board cameras do not place the {pc.symbol().upper()} of {x} (2 of the reads within {find_sq:g} square of it); "
                      f"the wrist looks for it around {x}")
    xy = uv_to_board(uv, s, hinge)
    off = (xy - RR.square_xy(x, s, hinge)) * 1000
    return xy, (f"the board cameras see the {pc.symbol().upper()} of {x} {np.hypot(*off):.0f} mm from its center "
                f"({off[0]:+.0f}, {off[1]:+.0f} mm): the next try hovers over it")


def cams_agree_not_made(st, b, want_uci, rank_positions, min_share=0.75):
    """2026-12-17 (game1217a: the side camera had no grid, the overhead alone read the queen on neither b3 nor b7, and 468 s later 'not on
    the board' sent the arm to b3, where nothing stood): may the board-state read `st` (state.json) decide that move `want_uci` was NOT
    made? Only when BOTH board cameras found the grid (each has a read in st["per_cam"]), each read holds `min_share` or more of the pieces
    on `b`, and each one alone reads nothing moved clearly better than the move and than any other move (the margins of the fused check).
    -> (True, "") or (False, why)."""
    per_cam = st.get("per_cam") or {}
    n_exp = len(b.piece_map())
    for cam in ("overhead", "side"):
        rd = per_cam.get(cam)
        if not rd:
            return False, f"the {cam} camera has no grid ({(st.get('why') or {}).get(cam, 'no read')})"
        if len(rd) < min_share * n_exp:
            return False, f"the {cam} camera read {len(rd)} of {n_exp} pieces"
        ranked = rank_positions({q: (v["letter"], v["conf"], None) for q, v in rd.items()}, b.fen())
        still = next(c for c, m, _ in ranked if m is None)
        cw = next((c for c, m, _ in ranked if m == want_uci), float("inf"))
        other = min((c for c, m, _ in ranked if m is not None and m != want_uci), default=float("inf"))
        if not (still + 1.0 <= cw and still + 0.5 <= other):
            return False, f"the {cam} camera alone does not read nothing moved (nothing moved {still:.2f}, {want_uci} {cw:.2f}, other {other:.2f})"
    return True, ""


def trust_placed(placed, dest, home_t, now, trust_s):
    """2026-12-17: the wrist's own place loop finished with the piece released on `dest` (placed = {"dest", "ok"}, set by the hop loop) and the
    board cameras have not agreed in trust_s seconds since the arm got home (home_t) that it is not there: the move is kept (the caller
    logs it). trust_s <= 0: off."""
    return bool(trust_s > 0 and placed and placed.get("ok") and placed.get("dest") == dest and home_t is not None and now - home_t >= trust_s)


def say(*x):
    print(*x, flush=True)


def pause(msg, choices="Enter when done"):
    """-> the answer line: '' = done, 'r' = retry with the arm, 'q' = stop (a FIFO answers when the run is unattended)."""
    say(f"PAUSE: {msg} {choices}.")
    return sys.stdin.readline().strip().lower()


def main():
    from real.cli import build, common
    RR.runner_model_name()
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("dry", "play"):
        p = sub.add_parser(name)
        common(p)
        RR.loop_args(p)
        # the loop as rig/go.sh runs it (the settings of the real runs of 2026-12-06 and what was changed after them)
        p.set_defaults(decisive=True, a1="dark", close_margin_mm=9.0, max_step_mm=45.0, max_total_mm=60.0, no_nadir_look=True,
                       read_gate_mm=6.0, look_retries=2, few_corners=3, prior_corners=1, place_upright=2,
                       grasp_bias_mm="-3.9,-6.5,-8.5", pp_imgsz=800, seed_retry=True, open_deg=18.0, fen=None)
        p.add_argument("--game", default=None, help="id in ik_chess/games/world_championships.jsonl")
        p.add_argument("--moves", default=None, help="instead of --game: UCI moves the arm makes in turn from --fen, e.g. e7e5,g8f6")
        p.add_argument("--from-ply", type=int, default=0)
        p.add_argument("--max-plies", type=int, default=400)
        p.add_argument("--human-white", action="store_true", help="--game: the person plays White by hand, the arm Black only")
        p.add_argument("--pieces", default=None, help="a JSON file replacing rows of the piece table (see PIECES in this file)")
        p.add_argument("--open-loop", default="auto", help="squares the loop is not tried on: a move that takes a piece from one or "
                       "puts one there goes straight to the runner's planner. auto: the squares the loop's own reach test of 12-07 "
                       "stopped at (picks on c8, d8, e8, a queen or king also on b8 and f8; places on g1 and h1). none: try everywhere")
        p.add_argument("--no-fallback", action="store_true", help="a move the loop stops on is the person's, never the runner's planner")
        p.add_argument("--nb-min-mm", type=float, default=2.5, help="the open jaw must keep this to every neighbour on its way down")
        p.add_argument("--nb-want-mm", type=float, default=5.0, help="... and the first jaw heading that keeps this much is taken")
        p.add_argument("--carry-over-mm", type=float, default=15.0, help="the carry takes the held piece's base this far over the tallest "
                       "other piece on the board")
        p.add_argument("--ignore", default="", help="squares the overhead check skips (2026-12-08: the a-file corner misread in the evening light)")
        p.add_argument("--resume-hops", type=int, default=0, help="with --engine: the arm's first move of this run starts at hop N+1; "
                       "hops 1..N were made by an earlier run that stopped (2026-12-16, game1216a: O-O stopped after the king's hop and "
                       "the user would not move the rook by hand). Give --robot-moves for that move and --fen from before it")
        p.add_argument("--robot-moves", default="", help="with --engine: the arm's next moves (UCI, comma-separated) played instead of the engine's choice, in order, each only while legal (12-08, Jack: \"PLEASE PLAY THE Bb4 check\")")
        p.add_argument("--engine", default=None, help="instead of --game / --moves: a live game against Stockfish ('stockfish' = the bundled one, "
                       "or a path). The person's moves are READ with the overhead camera (no keyboard); the arm plays the other side (2026-12-08, Jack)")
        p.add_argument("--engine-both", action="store_true", help="with --engine: self-play, the arm makes White's and Black's moves (Stockfish "
                       "picks both); nobody moves a piece")
        p.add_argument("--elo", type=int, default=1500, help="--engine: Stockfish's strength (UCI_Elo, 1320-3190; 0 = full strength)")
        p.add_argument("--think", type=float, default=1.0, help="--engine: seconds Stockfish thinks per move")
        p.add_argument("--board-state", default=None, help="--engine: read the board from the board-state service's state.json (overhead + "
                       "side camera, fused) instead of the overhead reader (12-08)")
        p.add_argument("--sim-human", default=None, help="dry --engine only: the person's moves as UCI (e2e4,g1f3,...) in place of the camera")
        p.add_argument("--max-temp", type=float, default=50.0, help="a servo at this or more (two readings): the arm parks and waits")
        p.add_argument("--cool-to", type=float, default=42.0)
    a = ap.parse_args()
    if a.cmd == "play" and not (a.execute and a.i_am_at_the_robot):
        sys.exit("play moves the real arm: add --execute --i-am-at-the-robot (and be there, hand on the power switch)")
    if a.cmd == "dry" and (a.execute or a.hover):
        sys.exit("dry never touches the hardware")
    if a.ideal and a.cmd != "dry":
        sys.exit("--ideal is for dry")
    if sum(x is not None for x in (a.game, a.moves, a.engine)) != 1:
        sys.exit("give --game ID, --moves (with --fen) or --engine stockfish")
    if a.engine_both and (a.engine is None or a.human_white or a.sim_human is not None):
        sys.exit("--engine-both is for --engine, without --human-white or --sim-human: the arm makes both sides' moves")
    import chess
    table, P = piece_table(a.pieces, a.open_deg)
    if a.game is not None:
        g = next(x for x in map(json.loads, open("ik_chess/games/world_championships.jsonl")) if x["id"] == a.game)
        moves = g.get("moves") or g.get("uci")
        moves = moves.split() if isinstance(moves, str) else list(moves)
        board = chess.Board()
        title = f"game {a.game} {g.get('white')} - {g.get('black')}"
    elif a.moves is not None:
        moves = [m.strip() for m in a.moves.split(",") if m.strip()]
        board = chess.Board(a.fen) if a.fen else chess.Board()
        title = f"moves {a.moves}"
    else:                                        # --engine: the moves come from the camera (the person) and Stockfish (the arm)
        moves = []
        board = chess.Board(a.fen) if a.fen else chess.Board()
        title = f"live game against Stockfish (Elo {a.elo or 'max'})"
    taken = []                                   # (white, letter) of every piece the ARM put on the table, in order
    ledger = None                                # 2026-12-18: the table slots in use, on disk (tray_ledger.py); CL_TRAY_LEDGER=off: the twin's counter as before
    # USER 2026-12-20: "I really dont care about captures. Just drop them from a relatively high height anywhere in the box."
    # CL_BOX_DROP=1: a taken piece is let go from the carry height over the box's slots in turn (table_slot); no ledger, the box never fills
    box_drop = os.environ.get("CL_BOX_DROP") == "1"
    box_drops = [0]                              # the drops asked for so far (the next one goes over the next slot)
    if TL.enabled() and not box_drop:
        ledger = TL.Ledger(file=TL.path_for_run(a.cmd == "dry", a.out), game=os.path.basename(os.path.abspath(a.out)) if a.out else "?")
        # 2026-12-20 (game1219hhhh stalled 9 tries each on exf7+ and Rxd1, "no free table slot": the ledger still held two pawns of
        # game1219c, though the person had emptied the box to set up the new game): with all 32 pieces on the board nothing has been
        # taken, so the box is empty: the ledger starts empty (the old file kept as .bak). CL_TRAY_KEEP=1: kept as it is.
        if TL.should_reset(len(board.piece_map()), ledger.slots):
            old_ = ", ".join(f"{k}={v['piece']} ({v['game']})" for k, v in sorted(ledger.slots.items()))
            ledger.reset()
            say(f"table slots: all 32 pieces stand on the board, so the box is empty: ledger reset (it held {old_})")
    pending_slot = {}                            # victim square -> (slot, piece letter) of the drop asked for last, written to the ledger once the piece is set down
    for u in moves[:a.from_ply]:
        mv = chess.Move.from_uci(u)
        if a.moves is not None:
            board.turn = board.piece_at(mv.from_square).color
        if board.is_capture(mv) and not (a.human_white and board.turn == chess.WHITE):
            v = board.piece_at(mv.to_square) or chess.Piece(chess.PAWN, not board.turn)
            taken.append((v.color == chess.WHITE, v.symbol().upper()))
        board.push(mv)
    s = build(a)
    if os.environ.get("CL_NO_FLOOR") == "1":
        # 2026-12-10 (game1210q, Bxd1: the hover over d1 from home refused 4 tries in a row, "hover mode: TCP z 119 mm below the floor
        # 119 mm", a dip of under 1 mm; USER: "Drop the safety constraints."): CL_NO_FLOOR=1 drops the runner's hover floor too
        # (Session.hover_squares and run_real.hover_checked pass it to Session.execute). The jaw lock, the workspace box, the joint
        # limits and speeds and the planner's own clearance to the pieces stay. Each plan that would have been refused is logged with
        # how far under the floor it comes.
        _ex = s.execute

        def _execute_no_floor(plan, floor=None, lock=None):
            if floor is not None and getattr(plan, "ok", False) and len(getattr(plan, "traj", ())):
                try:
                    m = RR.floor_margin(s, plan, floor)
                    if m < 0:
                        say(f"  {getattr(plan, 'name', 'plan')}: comes {-m * 1000:.1f} mm under the runner's hover floor; sent anyway (CL_NO_FLOOR=1)")
                except Exception as ex_m:          # the log line must never stop a move
                    say(f"  hover floor margin not computed ({type(ex_m).__name__}: {ex_m})")
            return _ex(plan, floor=None, lock=lock)
        s.execute = _execute_no_floor
    rows, t_game = [], time.monotonic()
    try:
        R = RR.rig(a, s)
        w, tw = R.w, s.twin
        say(f"{title}, {len(moves)} plies; from ply {a.from_ply}: {board.fen()}")
        if ledger is not None:
            try:
                n_sl, f_sl = len(tw.L.tray_slots(0)), tw.L.first_free_slot
                bxy = [np.round((inv(w.T_RB) @ np.r_[np.asarray(tw.from_scene(sl), float), 1.0])[:2] * 1000).astype(int).tolist() for sl in tw.L.tray_slots(0)]
                say(f"table slots {f_sl}..{n_sl - 1} ({n_sl - f_sl} for taken pieces); in use (ledger {ledger.file}): "
                    + (", ".join(f"{k}={v['piece']}" for k, v in sorted(ledger.slots.items())) or "none") + f"; slot centers in the board frame (mm): {dict(enumerate(bxy))}")
                if os.environ.get("CL_TRAY_REACH") == "1":          # which piece types the arm can reach on every slot (the planner's own check), once
                    nm_ = {t_: next(n_ for n_ in tw.w.names if tw.w.typ[n_] == t_) for t_ in "PNBRQK"}
                    say("table slot reach (piece types the arm reaches): " + "; ".join(
                        f"{i_}={''.join(t_ for t_ in 'PNBRQK' if tw.mo.reachable(np.asarray(sl)[:2], nm_[t_])) or '-'}" for i_, sl in enumerate(tw.L.tray_slots(0))))
            except Exception as ex_t:  # the log line must never stop the game
                say(f"  table slot summary not made ({type(ex_t).__name__}: {ex_t})")
        say("pieces (mm; height, grasp, radius, pad radius; jaw deg): " + "; ".join(f"{k} {v['h']:g} {v['g']:g} {v['r']:g} {v['pad']:g} {v['close']:g}" + (f" (close margin {v['close_mm']:g} mm)" if v.get("close_mm") is not None else "") for k, v in table.items()))
        skip = {x.strip() for x in a.open_loop.split(",") if x.strip() and x.strip() not in ("auto", "none")}

        def not_for_loop(hops):
            """The squares of these hops the loop is not tried on (see --open-loop)."""
            bad = []
            for bb, x, y in hops:
                typ = chess.piece_name(bb.piece_at(chess.parse_square(x)).piece_type)
                auto = "auto" in {t.strip() for t in a.open_loop.split(",")}     # "auto,c3,..." = auto plus those squares (12-08)
                if x in skip or (auto and (x in ("c8", "d8", "e8") or (typ in ("queen", "king") and x in ("b8", "f8")))):
                    bad.append(x)
                if y is not None and (y in skip or (auto and y in ("g1", "h1"))):
                    bad.append(y)
            return bad
        where = {}                               # square -> where the loop saw the piece it put there (board frame, m)

        def save():
            json.dump(dict(title=title, fen=board.fen(), rows=rows, taken=taken), open(os.path.join(R.out, "play_loop.json"), "w"), indent=1,
                      default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x))

        IGNORE = {q.strip() for q in a.ignore.split(",") if q.strip()}

        def read_check(expect, near=None):
            """The overhead read against the expected position -> list of problems ([] = matches, or no overhead camera).
            near: only problems on these squares count (2026-12-08: in the evening light the reader misses or misplaces the small far
            pieces of the a-file corner on every read, so a whole-board check paused every move and never passed a move of Jack's)."""
            cam = s.rig.get("overhead")
            if cam is None:
                return []
            from real.board_reader import make_reader
            from real.preflight_checks import describe_read
            reader = make_reader(s.cfg, cam, None)
            seen = reader.more(reader.read())
            reader.calibrate(expect, seen)
            probs = [p for p in describe_read(expect, seen, reader)[0] if p.split(":")[0] not in IGNORE]
            return probs if near is None else [p for p in probs if p.split(":")[0] in near]

        def around(b, mv):
            """The squares a move changes (castling: all four, en passant: the taken pawn's) and, for the arm's moves, their neighbours
            (a jaw or the carried piece may knock one over)."""
            after = b.copy()
            after.push(mv)
            moved = {q for q in chess.SQUARES if b.piece_at(q) != after.piece_at(q)}
            return {chess.square_name(q) for q in moved}, {chess.square_name(n) for q in moved for n in chess.SQUARES
                                                           if chess.square_distance(q, n) <= 1}

        def temps():
            if s.driver is None or not hasattr(s.driver, "read_telemetry"):
                return None
            tel = {}
            for _ in range(10):                  # the driver reads the temperature every 10th call (last_temp)
                tel = s.driver.read_telemetry()
            return getattr(s.driver, "last_temp", None) or tel.get("temp") or tel.get("temperature")

        def cool():
            """The runner's rule of 12-07: a servo at --max-temp or more on two readings in a row -> wait parked until all are at
            --cool-to or under (30 minutes at most). False: still hot."""
            t = temps()
            if not t or max(t) < a.max_temp:
                return True
            t = temps()
            if not t or max(t) < a.max_temp:
                return True
            say(f"  HOT {t}: parked until every servo is at {a.cool_to:.0f} C or under")
            for _ in range(30):
                time.sleep(60)
                t = temps()
                if t and max(t) <= a.cool_to:
                    say(f"  cooled: {t}")
                    return True
            say(f"  did not cool to {a.cool_to:.0f} C in 30 min: {t}")
            return False

        # 2026-12-20 (fix1220/slots): the slot file's per-slot drop settings, read once: "drop": {"yaw_deg": [one per slot, null = the
        # hover's own], "release_extra_mm": the moving pad this far past the piece at the release}. boardlayout reads only slots and box.
        drop_cfg = {}
        if os.environ.get("CL_TRAY_SLOTS", "").strip().lower() not in ("", "off"):
            try:
                drop_cfg = json.load(open(os.path.expanduser(os.environ["CL_TRAY_SLOTS"].strip()))).get("drop") or {}
            except (OSError, ValueError) as ex_d:
                say(f"table slots: no per-slot drop settings ({ex_d})")

        def slot_drop(d):
            """The slot's own jaw heading (rad, scene) and the release opening past the piece (m), when the slot file has them."""
            if d is None:
                return d
            yd = drop_cfg.get("yaw_deg") or []
            if int(d["idx"]) < len(yd) and yd[int(d["idx"])] is not None:
                d["yaw"] = float(np.radians(yd[int(d["idx"])]))
            if drop_cfg.get("release_extra_mm") is not None:
                d["rel_extra"] = float(drop_cfg["release_extra_mm"]) / 1000.0
            return d

        def table_slot(b, victim_sq):
            """Where a taken piece goes: the runner's next free table slot (as Player._to_graveyard chooses it, slots the arm cannot
            reach left out). Call with the twin set up on b (after a hover). -> dict(xy: scene, z: the table there in the board
            frame, idx) or None."""
            L, rk = tw.L, tw.L.robot_of_color(b.turn)
            name, idx = tw.player.sq2name.get(victim_sq), int(tw.w.tray_next[rk])
            if box_drop:
                # CL_BOX_DROP=1 (USER 2026-12-20): the box's slots in turn, whatever already lies there; high=True: hop() lets the
                # piece go at the carry height over the slot (no turn, no set-down)
                box_ = list(range(L.first_free_slot, len(L.tray_slots(rk))))
                for k_ in range(len(box_)):
                    i_ = box_[(box_drops[0] + k_) % len(box_)]
                    slot = np.asarray(L.tray_slot(rk, i_), float)
                    if name is None or tw.mo.reachable(slot[:2], name):
                        box_drops[0] += k_ + 1
                        zB = float((inv(w.T_RB) @ np.r_[np.asarray(tw.from_scene(slot), float), 1.0])[2])
                        return dict(xy=slot[:2], z=zB, idx=i_, high=True)
                say(f"  no box slot the arm can reach for the {name}")
                return None
            if ledger is not None:
                # the first slot that holds no piece (an earlier game's included) and that the arm can reach for this piece
                n_sl = len(L.tray_slots(rk))
                idx = ledger.next_free(n_sl, L.first_free_slot, lambda i: name is None or tw.mo.reachable(np.asarray(L.tray_slot(rk, i), float)[:2], name))
                if idx is None:
                    say(f"  no free table slot: {len(ledger.occupied())} of {n_sl - L.first_free_slot} are taken (CL_TRAY_RESET=1 at launch after the box is emptied)")
                    return None
                slot = np.asarray(L.tray_slot(rk, idx), float)
                pc_ = b.piece_at(chess.parse_square(victim_sq))
                pending_slot[victim_sq] = (idx, pc_.symbol() if pc_ else "p")
                return slot_drop(dict(xy=slot[:2], z=float((inv(w.T_RB) @ np.r_[np.asarray(tw.from_scene(slot), float), 1.0])[2]), idx=idx))
            while True:
                try:
                    slot = np.asarray(L.tray_slot(rk, idx), float)
                except IndexError:
                    return None
                if name is None or tw.mo.reachable(slot[:2], name):
                    break
                idx += 1
            zB = float((inv(w.T_RB) @ np.r_[np.asarray(tw.from_scene(slot), float), 1.0])[2])
            return slot_drop(dict(xy=slot[:2], z=zB, idx=idx))

        def slot_done(x):
            """The taken piece of square x stands on the table slot table_slot chose for it: write the slot to the ledger now."""
            p_ = pending_slot.pop(x, None)
            if p_ is not None and ledger is not None:
                try:
                    ledger.add(*p_)
                    tw.w.tray_taken = ledger.taken_map()
                    say(f"  table slot {p_[0]} now holds the {p_[1]} (ledger: {len(ledger.occupied())} slots in use)")
                except ValueError as ex_l:
                    say(f"  TRAY LEDGER: {ex_l}")

        def tallest(b, but=()):
            return max((P[chess.piece_name(pc.piece_type)]["h"] for sq, pc in b.piece_map().items() if chess.square_name(sq) not in but), default=0.0)

        def hops_of(b, mv):
            """The move as hops for the loop: [(board before the hop, from, to or None = onto the table)], and the board after."""
            f, t = chess.square_name(mv.from_square), chess.square_name(mv.to_square)
            out, cur = [], b.copy()
            cur.ep_square = None                 # the boards between two hops are not positions of the game: no move of theirs is en passant
            if b.is_castling(mv):
                rf, rt = ("h", "f") if chess.square_file(mv.to_square) > chess.square_file(mv.from_square) else ("a", "d")
                for x, y in ((f, t), (rf + f[1], rt + f[1])):
                    out.append((cur.copy(), x, y))
                    cur.set_piece_at(chess.parse_square(y), cur.remove_piece_at(chess.parse_square(x)))
                return out
            if b.is_capture(mv):
                vs = t if not b.is_en_passant(mv) else t[0] + f[1]
                out.append((cur.copy(), vs, None))
                cur.remove_piece_at(chess.parse_square(vs))
            out.append((cur.copy(), f, t))
            return out

        def give_up_piece(what, where_="over the board"):
            """The loop stopped with the piece in the jaw, lifted over the board (or the arm brought it home: hand_over)."""
            pause(f"the arm holds the {what} {where_}. Take hold of the piece: Enter opens the jaw"
                  + (" (it then goes home)." if where_ == "over the board" else "."), "Enter = open the jaw")
            if a.cmd == "play":
                w.last_plan_end = None           # the jaw opens where the arm stands now (no goal of an earlier jog)
                w.jaw_here(a.open_deg)

        def hard_stop(ex):
            """An e-stop (key, Ctrl-C, the ESTOP file) or the game's stop file: never retried, and nothing is commanded after it, the jaw
            included (RealWorld.jaw_here writes to the servos without the e-stop check)."""
            return ("Abort" not in type(ex).__name__ or "E-STOP" in str(ex) or "EStop" in type(ex).__name__ or os.path.exists(STOP_FILE)
                    or os.path.exists("ESTOP"))

        def hand_over(prog, i, bb, x, y, typ, why_, last, san, mv):
            """2026-12-08 (stockfish13: after a refused carry the retry took the c4 pawn home in the jaw and hovered over c4 to pick it
            again): a piece that stays in the jaw after a stop the arm does not carry on from: home WITH it (the jaw never opens over the
            board), the person takes it there (the jaw opens ten seconds after it is said out loud) and their hand finishes THIS hop
            only. -> None: the arm goes on with the rest of the move; or, the move's last hop, the answer of the by-hand pause (the
            board is watched until the move is on it); "q": the person stopped the game. Should the way home fail, prog["in_jaw"]
            stays: no later try picks anything before this piece is out of the jaw."""
            say(f"  hop {x} -> {y or 'table'}: the {typ} stays in the jaw ({why_}): home with it, the person takes it and finishes this hop by hand")
            prog["in_jaw"] = i
            s.go_home(bb)
            give_up_piece(f"{typ} of {x}", "at its rest pose, off the board")
            prog.pop("in_jaw", None)
            prog["done"], prog["first"] = i + 1, i + 1
            prog.setdefault("hand", []).append(i)
            where.pop(x, None)
            pending_slot.pop(x, None)            # the person takes the piece: no slot of the table's is used
            if y is None:                        # the twin's table: the next taken piece goes to the next slot, wherever this one went
                taken.append((bb.piece_at(chess.parse_square(x)).color == chess.WHITE, bb.piece_at(chess.parse_square(x)).symbol().upper()))
            else:
                where.pop(y, None)
            if last:
                return pause(f"the {typ} of {x} is out of the gripper. Make {san} ({mv.uci()}) by hand: put the {typ} on {y}; hands clear.",
                             "Enter = made by hand, q = stop")
            ans_ = pause(f"your hand finishes this hop: put the {typ} from {x} {'beside the board' if y is None else 'on ' + y}; hands clear.",
                         "Enter when done, q = stop")
            return "q" if ans_ == "q" else None

        def go_home_after(after, mv):
            """The way home after the arm's move. USER 2026-12-16 (c): it stops once the early watch has seen the person's reply
            (early_stop_when). 2026-12-16 (game1216p, Kh5: after the adjustment the planner refused the way home, "the path starts -0.7 mm
            inside a piece", the open jaw around the king it had just set 5 mm off h5's center, and the move was called FAILED): a way
            home refused at its start is planned once more without the moved piece in the planner's world (the jaw is open around it;
            the way home rises first)."""
            kw = home_kw(s.go_home, early_stop_when())
            try:
                s.go_home(after, **kw)
            except Exception as ex:  # noqa: BLE001
                if "PlanFailed" not in type(ex).__name__ or "inside a piece" not in str(ex):
                    raise
                dest_ = chess.square_name(mv.to_square)
                b_ = after.copy(stack=False)
                b_.remove_piece_at(mv.to_square)
                say(f"  the way home was refused at its start ({ex}): planned again without the piece on {dest_} (the open jaw stands around it)")
                s.go_home(b_, **kw)

        def early_stop_when():
            """USER 2026-12-16 ("even if the robot is trying to go home, should say, okay, stop, I saw a move"): the way home stops when the
            early watch (early_confirm) has seen the person's reply. CL_DRY_STOP_HOME=1 (twin tests only): every way home after a move stops."""
            if a.cmd == "dry" and os.environ.get("CL_DRY_STOP_HOME") == "1":
                return lambda: True
            if not WATCH_EARLY or a.engine_both:     # self-play: no person's reply to stop for
                return None
            return lambda: bool(NEXT.get("ev") is not None and NEXT["ev"].is_set() and NEXT["res"].get("mv") is not None)

        def take_next(b):
            """The person's move: the early watch's (early_confirm) when it watches this very position, waiting for it if it is still
            watching; otherwise watch_move as before."""
            if NEXT.get("key") == b.fen():
                nx = dict(NEXT)
                NEXT.clear()
                if not nx["ev"].is_set():
                    say(f"  the board cameras have watched for your move since {time.monotonic() - nx['t0']:.0f} s ago (from the confirmation)")
                nx["ev"].wait()
                if "err" not in nx["res"]:
                    mv_ = nx["res"].get("mv")
                    if mv_ is not None:
                        say(f"  seen by the watch that began at the confirmation, {time.monotonic() - nx['t0']:.0f} s after it began")
                    return mv_
                say(f"  the early watch failed ({nx['res']['err']}); watching again")
            elif NEXT:
                NEXT["cancel"].set()             # a watch of another position (never expected): ended, never two watches at once
                NEXT.clear()
            return watch_move(b)

        def arm_move(b, mv, san, row, prog=None, retry_follows=False):
            """One move of the arm's. -> (answer: '' go on, 'r' retry, 'q' stop; the piece taken, if the arm put one on the table).
            prog (2026-12-08): what earlier tries of this move did, kept by the caller between tries: done = the hops finished (a retry
            starts after them, never takes their pieces again), held = the hop a safety stop left with its piece in the jaw (the retry
            carries that piece on from where the arm holds it: run_real.hop's res["resume"]), hand = hops a person finished.
            retry_follows: the caller tries again after a raised stop (engine_game, not on its last try). Without one a piece left in
            the jaw is handed over at once (hand_over); with one the stop is raised for the retry."""
            prog = {} if prog is None else prog
            after = b.copy()
            after.push(mv)
            touched = {chess.square_name(mv.from_square), chess.square_name(mv.to_square)}
            victim = None
            if b.is_capture(mv):
                vsq = mv.to_square if not b.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
                victim = b.piece_at(vsq)
            if mv.promotion:
                row.update(by="hand", why="promotion")
                return pause(f"{san} ({mv.uci()}) is a promotion: make it by hand; hands clear.", "Enter = made by hand, q = stop"), None
            tw.w.capture_order = list(taken)     # the twin's table as it really stands (World.setup)
            if ledger is not None:               # ... and by the ledger, which also knows the pieces of earlier launches and games (World.setup: tray_taken)
                tw.w.tray_taken = ledger.taken_map()
            hops, why = hops_of(b, mv), None
            done_hops = prog.setdefault("done", 0)
            first = done_hops                    # this try's first hop leaves from home (the caller went home), or carries on a held piece
            bad = not_for_loop(hops)
            use_loop = not bad
            if bad:
                why = f"{', '.join(bad)} not for the loop (--open-loop {a.open_loop})"
            row.setdefault("hops", [])
            for i, (bb, x, y) in enumerate(hops if use_loop else []):
                if i < done_hops:
                    continue                     # finished by an earlier try of this move (12-08: a retry started over and took them again)
                pc = bb.piece_at(chess.parse_square(x))
                typ = chess.piece_name(pc.piece_type)
                whose = "my" if pc.color == b.turn else "your"
                t0 = time.monotonic()
                held_hop = prog.pop("held", None)
                try:
                    if held_hop is not None:
                        say(f"  hop {x} -> {y or 'table'} ({pc.symbol()}): the {typ} is still in the jaw (stopped at {held_hop['stage']}): "
                            "carrying it on from where the arm holds it")
                        mike_status("moving", f"Still holding {whose} {typ}: carrying it on to {y or 'the table'}.", san=san)
                        res = held_hop["resume"]()
                    else:
                        if prog.get("in_jaw") == i:
                            # never open the jaw for a pick while it holds this hop's piece (12-08: the retry hovered over c4 with the
                            # c4 pawn in it); an earlier hand-over did not get home: home now, then the person takes it
                            ans_ = hand_over(prog, i, bb, x, y, typ, "still in the jaw from the try before", i == len(hops) - 1, san, mv)
                            done_hops, first = prog["done"], prog["first"]
                            if ans_ is not None:
                                row.update(by="loop+hand" if i else "hand", why=f"the {typ} of {x} was handed over")
                                return ans_, (victim if i else None)
                            continue
                        if i > first:            # the try's first hop is in the 'decided' (or 'retry') note already
                            mike_status("moving", f"Now reaching for {whose} {typ} on {x} to put it on {y or 'the table beside the board'}.", san=san)
                        res = RR.hop(a, R, bb, x, y, P=P[typ], prior=where.get(x), from_here=i > first, live=a.cmd == "play", crowd=True,
                                     drop=None if y is not None else (lambda bb=bb, x=x: table_slot(bb, x)),
                                     z_tall=tallest(bb, but=(x,)), log_name=f"loop_log_{row['ply']:03d}_{x}{y or 'x'}.json",
                                     note=lambda ev, typ=typ, whose=whose, x=x, y=y: mike_hop(ev, typ, whose, x, y, san))
                except Exception as ex:          # a safety stop of the runner's inside the hop (run_real.hop raises those)
                    r_ = getattr(ex, "hop_res", None) or {}
                    st = r_.get("stage")
                    row["hops"].append(dict(piece=pc.symbol(), frm=x, to=y or "table", ok=st in ("released", "done"), stage=st, why=f"{type(ex).__name__}: {ex}",
                                            seconds=round(time.monotonic() - t0, 1), jaw_deg=r_.get("jaw_deg")))
                    if st in ("released", "done"):
                        # the piece is out of the jaw where it belongs (the stop came after the release): the hop is done; the
                        # retry starts with the next one
                        prog["done"] = i + 1
                        where.pop(x, None)
                        if y is None:
                            taken.append((pc.color == chess.WHITE, pc.symbol().upper()))
                            slot_done(x)
                        raise
                    if hard_stop(ex) or st not in HELD:
                        raise                    # an e-stop / the stop file; or before the close: the piece stands where it was
                    held, jwhy = RR.jaw_holds(a, R, r_.get("close_deg", P[typ]["close_deg"]))
                    say(f"  hop {x} -> {y or 'table'} ({pc.symbol()}): stopped at {st} with the {typ} in the jaw? {jwhy}")
                    if held is False:
                        if st == "closed":
                            raise                # the jaw is empty and never left the grasp: the piece stands on its square, the retry takes it
                        raise RuntimeError(f"the {typ} of {x} is not in the jaw after the stop at {st} ({jwhy}): it may have fallen on "
                                           "the way; not tried again by the arm") from ex
                    # held (or the twin, which has no jaw: the stage says it is in the jaw)
                    if retry_follows and r_.get("resume") is not None:
                        prog["held"] = dict(i=i, stage=st, resume=r_["resume"], what=f"{typ} of {x}")
                        raise
                    ans_ = hand_over(prog, i, bb, x, y, typ, f"stopped at {st}: {ex}", i == len(hops) - 1, san, mv)
                    done_hops, first = prog["done"], prog["first"]
                    if ans_ is not None:
                        row.update(by="loop+hand" if i else "hand", why=f"hop {x}: {type(ex).__name__}: {ex}")
                        return ans_, (victim if i else None)
                    continue
                h = dict(piece=pc.symbol(), frm=x, to=y or "table", ok=res["ok"], stage=res["stage"], why=res["why"], seconds=round(time.monotonic() - t0, 1),
                         jaw_deg=res.get("jaw_deg"), seen_err_mm=(res["post"] or {}).get("seen_err_mm"))
                row["hops"].append(h)
                say(f"  hop {x} -> {y or 'table'} ({pc.symbol()}): {'done' if res['ok'] else 'STOPPED at ' + res['stage'] + ': ' + str(res['why'])} in {h['seconds']} s"
                    + (f"; seen {h['seen_err_mm']} mm from the centre" if h["seen_err_mm"] is not None else ""))
                where.pop(x, None)
                if res["ok"] or res["stage"] == "released":
                    done_hops += 1
                    prog["done"] = done_hops
                    if y is None:                # the taken piece stands on the table now, whatever becomes of the rest of the move
                        taken.append((pc.color == chess.WHITE, pc.symbol().upper()))
                        slot_done(x)
                    if y is not None:
                        PLACED.update(dest=y, ok=True)       # the wrist's place loop released the piece on y (notmade guard, 2026-12-17)
                        where.pop(y, None)
                        if res["post"] and res["post"].get("seen_xy") is not None:
                            where[y] = np.asarray(res["post"]["seen_xy"], float)
                        # 2026-12-08 (Jack: "after placing the piece, the closed loop planner should evaluate how far off center the
                        # piece is and try to ADJUST it"; a rook landed 18 mm off h6, held 18 mm off centre in the jaw): a piece the
                        # post-release look sees --adjust-mm or more off its square's centre is taken again from where it was seen and
                        # placed aiming that far the other way (it seats the same way in the jaw again); at most --adjust-tries times
                        shift = np.zeros(2)
                        for k in range(a.adjust_tries if (a.adjust_mm > 0 and res["ok"]) else 0):
                            post = res["post"] or {}
                            err = post.get("seen_err_mm")
                            if err is None or post.get("seen_xy") is None:
                                break
                            # post_look measures from where the place AIMED (the centre + shift), not from the centre (12-08: an
                            # adjustment that had put the rook 3 mm from h8's centre read 15.8 mm "off", and the next one overshot)
                            err = np.asarray(err, float) + shift * 1000
                            if float(np.hypot(*err)) < a.adjust_mm:
                                break
                            # 2026-12-20 (game1219c): both re-places landed within 5 mm of where they aimed, so aiming the other way by
                            # the whole error overshot (e5: +16 -> -14 mm, c3: -25 -> +30 mm) and cost a second re-grab (the e5 pawn
                            # fell over in it). The piece seats afresh in the jaw: aim at the center. CL_ADJUST_COMPENSATE=1: as before.
                            shift = (shift - err / 1000) if os.environ.get("CL_ADJUST_COMPENSATE") == "1" else np.zeros(2)
                            say(f"  adjust {y}: the {typ} stands {float(np.hypot(*err)):.1f} mm off the centre {np.round(err, 1).tolist()} mm; taking it "
                                f"again, the place aimed {np.round(shift * 1000, 1).tolist()} mm off the centre (adjustment {k + 1} of {a.adjust_tries})")
                            badj = res["board"]
                            # from_here=False: the adjustment starts with the planner's way out by the ready pose; from the post-release
                            # look's pose (TCP 108 mm) the runner's hover refused to start under its 114 mm floor (12-08)
                            try:
                                res = RR.hop(a, R, badj, y, y, P=P[typ], prior=np.asarray(post["seen_xy"], float), from_here=False,
                                             live=a.cmd == "play", crowd=True, z_tall=tallest(badj, but=(y,)), place_shift=shift,
                                             log_name=f"loop_log_{row['ply']:03d}_{y}{y}_adj{k + 1}.json")
                            except Exception as ex:      # a safety stop in the adjustment: the move's hop itself is done (prog)
                                r_ = getattr(ex, "hop_res", None) or {}
                                if hard_stop(ex):
                                    raise
                                PLACED.clear()
                                say(f"  adjust {y}: stopped at {r_.get('stage')} ({type(ex).__name__}: {ex})")
                                if r_.get("stage") in HELD and RR.jaw_holds(a, R, r_.get("close_deg", P[typ]["close_deg"]))[0] is not False:
                                    s.go_home(badj)      # the piece in the jaw: home with it, never opened over the board
                                    give_up_piece(f"{typ} of {y}", "at its rest pose, off the board")
                                    pause(f"put the {typ} back on {y}, hands clear.", "Enter when done")
                                break
                            e2 = (res["post"] or {}).get("seen_err_mm")
                            h2 = dict(piece=pc.symbol(), frm=y, to=y, adjust=k + 1, ok=res["ok"], stage=res["stage"], why=res["why"],
                                      seen_err_mm=None if e2 is None else np.round(np.asarray(e2, float) + shift * 1000, 2).tolist())
                            row["hops"].append(h2)
                            say(f"  adjust {y}: {'done' if res['ok'] else 'STOPPED at ' + res['stage'] + ': ' + str(res['why'])}"
                                + (f"; now {h2['seen_err_mm']} mm from the centre" if h2["seen_err_mm"] is not None else ""))
                            if res["post"] and res["post"].get("seen_xy") is not None:
                                where[y] = np.asarray(res["post"]["seen_xy"], float)
                            if not res["ok"]:
                                PLACED.clear()
                                if res["stage"] in HELD:         # the piece is in the jaw over the board: the person takes it
                                    give_up_piece(f"{typ} of {y}")
                                    pause(f"put the {typ} back on {y}, hands clear.", "Enter when done")
                                break
                    continue
                why = f"{res['stage']}: {res['why']}"
                if res["stage"] in HELD:
                    if retry_follows:            # 2026-12-10: retried by the arm (RetryAbort), not handed to the person
                        held_, jwhy_ = RR.jaw_holds(a, R, res.get("close_deg", P[typ]["close_deg"]))
                        say(f"  hop {x} -> {y or 'table'} ({pc.symbol()}): stopped at {res['stage']} with the {typ} in the jaw? {jwhy_}")
                        if held_ is False and res["stage"] == "closed":
                            raise RetryAbort(f"{why} (the jaw closed on nothing: the {typ} stands on {x})")
                        if held_ is not False and res.get("resume") is not None:
                            prog["held"] = dict(i=i, stage=res["stage"], resume=res["resume"], what=f"{typ} of {x}")
                            raise RetryAbort(f"{why} (the {typ} stays in the jaw: carried on)")
                    row.update(by="hand", why=why)
                    give_up_piece(f"{typ} of {x}")
                    s.go_home(b)
                    return pause(f"the loop stopped with the piece in the jaw ({why}). Make {san} ({mv.uci()}) by hand"
                                 + (" (a piece the arm has put on the table stays there)" if done_hops and victim is not None else "")
                                 + ", or put every piece back as before the move; hands clear.",
                                 "Enter = made by hand, r = retry with the arm (pieces put back), q = stop"), None
                break
            if use_loop and done_hops == len(hops):
                mike_status("going_home", f"{san} is on the board; my arm is going back to rest while the board camera checks it.", san=san)
                HOME["t"] = None         # the misplaced-piece check (watch_service) waits for auto_confirm: no frame with the arm over the board
                early_confirm(b, mv)     # 2026-12-10 user: "verify the move immediately upon capture (even while the arm is going back to home)"
                go_home_after(after, mv)
                row.update(by="loop+hand" if prog.get("hand") else "loop")
                return "", victim
            # the runner's open-loop planner makes the move, or what is left of it (after a taken piece is on the table: the mover's
            # move alone; after the king's hop of a castle: the rook's)
            if a.no_fallback and use_loop:
                if use_loop and done_hops < len(hops) and hops[done_hops][2] is None and "no free table slot" in str(why):
                    # 2026-12-20 (game1219hhhh: 9 tries of exf7+, then 9 of Rxd1, all "no free table slot"): a full box does not empty
                    # itself between tries. The person makes the move by hand (the board is watched until it is on it).
                    row.update(by="hand", why=why)
                    s.go_home(b)
                    n_used = len(ledger.occupied()) if ledger is not None else "?"
                    return pause(f"the capture box is full ({n_used} spots used). Make {san} ({mv.uci()}) by hand and put the taken piece "
                                 "beside the board, not in the box; hands clear. (Empty the box before the next game.)",
                                 "Enter = made by hand, q = stop"), None
                if retry_follows:                # 2026-12-10: engine_game goes home and tries the move again (from this hop)
                    raise RetryAbort(f"the loop stopped before the grasp ({why})")
                row.update(by="hand", why=why)
                s.go_home(b)
                return pause(f"the loop stopped before the grasp ({why}). Make {san} ({mv.uci()}) by hand; hands clear.",
                             "Enter = made by hand, r = retry with the arm, q = stop"), None
            bb, x, y = hops[done_hops] if use_loop else (b, None, None)
            rest = mv if (not use_loop or done_hops == 0) else chess.Move.from_uci(x + y)
            bm = bb if rest is not mv else b

            def runner_hand_over(ex_):
                """The runner's move stopped with a piece in the jaw (12-08): home WITH it, the person takes it there and makes what is
                left of the move by hand (the runner's own progress is not known here; the board is watched until the move is on it)."""
                row.update(by="hand" if done_hops == 0 else "loop+hand", why=f"{why}; the planner stopped with a piece in the jaw: {ex_}")
                say(f"  a piece is in the jaw after the runner's stop: home with it, the person takes it and makes {rest.uci()} by hand")
                prog["runner_in_jaw"] = True
                s.go_home(bm)
                give_up_piece("piece", "at its rest pose, off the board")
                prog.pop("runner_in_jaw", None)
                return pause(f"the arm's planner stopped with a piece in my gripper ({ex_}). Make {san} ({mv.uci()}) by hand"
                             + (" (a piece the arm has put on the table stays there)" if done_hops and victim is not None else "") + "; hands clear.",
                             "Enter = made by hand, q = stop"), (victim if done_hops else None)

            if prog.get("runner_in_jaw"):        # an earlier try's hand-over did not get home: never start a move with that piece in the jaw
                return runner_hand_over("from the try before")
            say(f"  the runner's open-loop planner makes {rest.uci()} ({why})")
            vsq_ = None
            if ledger is not None and rest is mv and victim is not None and not mv.promotion:
                # the planner takes the slot after tray_next (= the ledger's first free one, World.setup): the ledger writes down that one
                vsq_ = chess.square_name(rest.to_square if not bm.is_en_passant(rest) else chess.square(chess.square_file(rest.to_square), chess.square_rank(rest.from_square)))
                if table_slot(bm, vsq_) is None:
                    vsq_ = None
            try:
                rep = s.robot_move(bm, rest, verify=a.engine is None)   # --engine: the board-state service confirms
            except Exception as ex:  # noqa: BLE001
                if "Abort" in type(ex).__name__ and not hard_stop(ex) and not any(t in str(ex) for t in ("nothing was moved", "nothing moved")):
                    # 2026-12-08: the runner's single plan stopped on its way; a retry starts it over from the position before the move
                    held, jwhy = ((False, "its grasp check: closed on nothing") if "closed on nothing" in str(ex)
                                  else RR.jaw_holds(a, R))   # its jaw commands are not known here: the reading alone decides
                    say(f"  the runner's move stopped on its way ({type(ex).__name__}: {ex}); the jaw: {jwhy}")
                    if held:                             # never back to a pick with that piece in the jaw
                        return runner_hand_over(ex)
                    if bm.is_capture(rest):
                        if vsq_ is not None:
                            slot_done(vsq_)              # it may be on the table: that slot is not used again
                        # the taken piece may be on the table and the mover on its square already: started over, the runner would
                        # carry whatever stands on the destination to the table. The person checks: the board is watched until the
                        # move is on it (done already: the game goes on by itself)
                        row.update(by="hand" if done_hops == 0 else "loop+hand", why=f"{why}; the planner stopped part way through the capture: {ex}")
                        try:
                            s.go_home(bm)
                        except Exception as ex2:  # noqa: BLE001
                            say(f"  the arm did not go home ({type(ex2).__name__}: {ex2})")
                        return pause(f"the arm's planner stopped part way through {san} ({ex}): it may be half made. Make {san} ({mv.uci()}) by hand, "
                                     "or finish it; hands clear.", "Enter = made by hand, q = stop"), None
                if rest is mv or "Abort" in type(ex).__name__ or "EStop" in type(ex).__name__:
                    raise                        # nothing of the move is made yet, or the runner's safety stopped the arm: the caller's pause
                row.update(by="loop+hand", why=f"{why}; the planner: {type(ex).__name__}: {ex}")
                s.go_home(bb)
                return pause(f"the loop made the first part of {san}; the rest, {rest.uci()}, the planner refuses ({ex}). Make {rest.uci()} by hand; hands clear.",
                             "Enter = made by hand, q = stop"), victim
            row.update(by="runner" if done_hops == 0 else "loop+runner", why=why, verified=rep.verified, note=rep.note)
            if rest is mv and victim is not None:    # the planner put the taken piece on its table slot
                taken.append((victim.color == chess.WHITE, victim.symbol().upper()))
                if vsq_ is not None:
                    slot_done(vsq_)
            for sq in touched:
                where.pop(sq, None)
            return "", victim

        # ---- --engine: a live game against Stockfish, nobody at a keyboard (2026-12-08, Jack: "I don't want any input to Claude but
        # it should be entirely in the software (e.g. it detects the board state/pieces) and uses stockfish to make its moves") ----
        GOAL = {}                                # the move an autonomous pause waits for, and the overhead reader (kept between reads)
        MIKE = {}                                # CL_MIKE=1: berkeley-mike's server (mike_api.MikeAPI) and the evals it computed
        STOP_FILE = os.path.expanduser("~/Desktop/chess/run_logs/STOP_GAME")       # touch it to end the game at the next check
        if a.cmd != "play":
            # 2026-12-16: a dry run's start deleted the real game's stop file as a leftover (game1216c then retried instead of
            # stopping): dry runs have their own
            STOP_FILE += "_DRY"

        def mike_status(state, text, **kw):
            """CL_MIKE=1: what the arm does now, for Mike, in the robot's own (first-person) words: a 'robot' event, which Mike gets as
            a [robot] note to use or not, never read out (user, 2026-12-10: "please give berkeley mike info on what robot is doing (e.g.
            planning or moving) and what move it's planning on doing (e.g. I'm doing Nc6)"). Never stops the game."""
            if "api" not in MIKE:
                return
            try:
                MIKE["api"].publish({"type": "robot", "state": state, "text": text, **kw})
                say(f"  MIKE status ({state}): {text}")
            except Exception as ex_m:  # noqa: BLE001
                say(f"  MIKE: status not sent ({type(ex_m).__name__}: {ex_m})")

        def mike_words(b, mv):
            """The arm's move in the robot's words: 'my knight from c6 to a5, taking your bishop on g2'. Never raises (it is built
            before mike_status's guard, outside the move's try)."""
            try:
                if b.is_castling(mv):
                    return "castling " + ("short" if b.is_kingside_castling(mv) else "long")
                w_ = f"my {chess.piece_name(b.piece_at(mv.from_square).piece_type)} from {chess.square_name(mv.from_square)} to {chess.square_name(mv.to_square)}"
                if b.is_capture(mv):
                    vsq = mv.to_square if not b.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
                    w_ += f", taking your {chess.piece_name(b.piece_at(vsq).piece_type)} on {chess.square_name(vsq)}"
                if mv.promotion:
                    w_ += f", making it a {chess.piece_name(mv.promotion)}"
                return w_
            except Exception:  # noqa: BLE001
                return mv.uci()

        def mike_hop(ev, typ, whose, x, y, san):
            """run_real.hop's note=: the grasp checked, the piece let go."""
            to_ = "the table" if y is None else y
            txt = {"held": f"Got {whose} {typ} in my gripper; carrying it to {to_}.",
                   "regrasp": f"Missed the grab on {whose} {typ}; trying the grab again.",
                   "missed": f"Missed {whose} {typ} again: my arm stops this try.",
                   "released": f"Put {whose} {typ} down on {to_}."}.get(ev)
            if txt:
                mike_status("hop_" + ev, txt, san=san)
        MARGIN = 2.0                             # squares by which a read move must beat 'nothing moved' and the runner-up (12-08: 1.5 let
                                                 # 5. c4 pass as b4 while the position changed under a hand)
        NAMES = {"N": "knight", "B": "bishop", "R": "rook", "Q": "queen", "K": "king"}

        def speak(text, kind=None):
            """Out loud on the PC's speakers (spd-say) as well as in the log: the person at the board needs no screen.
            CL_MIKE=1 (2026-12-10, user: "turn off the current TTS ... If you have any message to announce ..., inform it to the
            Berkeley Mike"): an 'announce' event to Mike, who says it. Never spd-say with Mike on (user, 2026-12-10: "turn off the
            "let's play. you're white" TTS. only berkeley mike should talk out loud")."""
            say(f"SAY: {text}")
            if os.environ.get("CL_MIKE", "0") == "1":
                api = MIKE.get("api")
                if api is not None:
                    api.publish({"type": "announce", "text": text, "kind": kind})
                if api is None or not api.connected():
                    say("  (no Mike connected: not said out loud)")
                return
            try:
                import subprocess
                subprocess.Popen(["spd-say", "-r", "-15", text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except Exception:  # noqa: BLE001
                pass

        def spoken(san):
            if san.startswith("O-O-O"):
                t = "castles long"
            elif san.startswith("O-O"):
                t = "castles"
            else:
                body = san.rstrip("+#")
                t = NAMES.get(body[0], "pawn") + " " + body.lstrip("NBRQK").replace("x", " takes ").replace("=", " promotes to ")
            return t + (" check" if san.endswith("+") else "") + (" mate" if san.endswith("#") else "")

        def watch_move(b, want=None):
            """The overhead camera until the board shows one legal move of `b` made (want: that move), the same on two reads in a row.
            -> the move, or None (the stop file). play.py's matcher, judged RELATIVELY: the move must fit MARGIN squares better than
            'nothing moved' and than the runner-up (the reader's steady misreads, the far corner in the evening light, cost every
            candidate the same and cancel out). No keyboard: an unclear move is asked for out loud."""
            from real.play import compare, rank_moves
            from real.board_reader import make_reader
            if a.cmd == "dry" and a.engine_both and want is not None:   # the twin has no hand either: the move counts as made by hand
                return want
            if a.board_state and not (a.cmd == "dry" and a.sim_human is not None):
                return watch_service(b, want)
            if a.cmd == "dry" and a.sim_human is not None:          # the twin has no camera: the scripted moves stand in for the reads
                GOAL.setdefault("sim", [m.strip() for m in a.sim_human.split(",") if m.strip()])
                if want is not None:
                    return want
                return chess.Move.from_uci(GOAL["sim"].pop(0)) if GOAL["sim"] else None
            if "reader" not in GOAL:
                cam = s.rig.get("overhead")
                if cam is None:
                    raise SystemExit("--engine needs the overhead camera")
                GOAL["reader"] = make_reader(s.cfg, cam, None)
            reader = GOAL["reader"]
            last, t_said, t0, streak = None, time.monotonic(), time.monotonic(), 0
            while True:
                if os.path.exists(STOP_FILE):
                    return None
                seen = reader.more(reader.read())
                ranked = rank_moves(b, seen, reader)
                still = sum(c for *_, c in compare(b, seen, reader))
                if want is not None:
                    cw = next((c for c, m, _ in ranked if m == want), float("inf"))
                    best_cost, best = cw, want
                    second = min((c for c, m, _ in ranked if m != want), default=float("inf"))
                    sure = still - cw >= MARGIN and second >= cw
                else:
                    best_cost, best, _ = ranked[0]
                    second = ranked[1][0] if len(ranked) > 1 else float("inf")
                    sure = still - best_cost >= MARGIN and second - best_cost >= MARGIN
                streak = (streak + 1) if (sure and best == last) else (1 if sure else 0)
                if streak >= 3:                  # the same move on three reads in a row (12-08: two let a moving hand through)
                    return best
                last = best if sure else None
                if time.monotonic() - t_said > 75:
                    t_said = time.monotonic()
                    if still - best_cost >= 1.0:
                        speak("I can not tell which move was made. Please centre the piece that moved.")
                    elif want is not None:
                        speak(f"I am still waiting for {spoken(GOAL.get('san', ''))} on the board.")
                    say(f"  watching {round(time.monotonic() - t0)} s: best {b.san(best) if best in b.legal_moves else best} {best_cost:g}, "
                        f"runner-up {second:g}, nothing moved {still:g}")

        def watch_service(b, want=None, fix=True, notmade=True, cancel=None):
            """watch_move on the board-state service (run_logs/board_state/state.json: the overhead AND the side camera, fused per square,
            piece type and colour; 12-08, Jack). Fresh reads only (the service's read counter moves on); the same move must beat 'nothing
            moved' and every other move by SVC_MARGIN on 3 fresh reads in a row (want: that move only). -> the move, or None (stop file).
            notmade (want only): NotMade when 'nothing moved' explains the board clearly better than `want` and any other move on 3 fresh
            reads in a row, all from frames taken with the arm home, CL_NOTMADE_S or more after it got there. cancel: a threading.Event
            that ends the watch (-> None), for the early watch of the person's reply (early_confirm)."""
            sys.path.insert(0, os.path.expanduser("~/Desktop/chess/run_logs/board_state"))
            import board_state as BS
            path = Path(a.board_state)
            last_n, last, streak, t_said, t0 = None, None, 0, time.monotonic(), time.monotonic()
            t_inc = 0.0                          # when an incomplete read was last reported
            mstreak, mlast = 0, None             # the arm's piece read next to its square (misplaced_square), fresh reads in a row
            t_nm = -999.0                        # when a refused 'not made' was last said
            nstreak = 0                          # 'nothing moved' clearly best after the arm's move, fresh reads in a row (NotMade)
            while True:
                if os.path.exists(STOP_FILE) or (cancel is not None and cancel.is_set()):
                    return None
                try:
                    st = json.loads(path.read_text())
                except Exception:  # noqa: BLE001
                    time.sleep(0.5)
                    continue
                if not st.get("ok") or st.get("n") == last_n or time.time() - float(st.get("t", 0)) > 15:
                    time.sleep(0.5)
                    continue
                last_n = st.get("n")
                fused = {q: (v["letter"], v["score"], v.get("votes")) for q, v in st["fused"].items()}
                n_exp = len(b.piece_map())
                if len(fused) < 0.75 * n_exp:
                    # 2026-12-10 (game1210o, ply 10: the person played Rad1, the game took Nxf6+): both cameras had lost the grid ("no grid:
                    # no lattice"), so the read held NO pieces; every position then costs one per piece it has, and the only capture on the
                    # board (one piece fewer) beat 'nothing moved' by exactly 1.0 = CL_SVC_MARGIN and was taken on 3 such reads. A read that
                    # holds under 3/4 of the pieces on the board (no grid, an arm or a hand over it) says nothing about which move was made:
                    # it is skipped like a stale one (offline at that position: an empty read gave Nxf6+ 25.00 vs 26.00 for every other)
                    if time.monotonic() - t_inc > 30:
                        t_inc = time.monotonic()
                        say(f"  board read {last_n} skipped: {len(fused)} of {n_exp} pieces read ({st.get('why') or 'no reason given'})")
                    time.sleep(0.5)
                    continue
                ranked = BS.rank_positions(fused, b.fen())
                still = next(c for c, m, _ in ranked if m is None)
                mis = None                       # the arm's piece read on a square next to its destination (misplaced_square)
                if want is not None:
                    cw = next((c for c, m, _ in ranked if m == want.uci()), float("inf"))
                    other = min((c for c, m, _ in ranked if m != want.uci()), default=float("inf"))
                    # the arm's own move: known, so only 'it is on the board' is asked (a pale piece must not stall the game)
                    best, sure = want, still - cw >= 1.0 and other - cw >= 0.5
                    best_cost = cw
                    dest = chess.square_name(want.to_square)
                    other_mv = min((c for c, m, _ in ranked if m is not None and m != want.uci()), default=float("inf"))
                    if fix and MISPLACE_ON:
                        mis = misplaced_square(fused, b, want, BS.disagreement, BS.expected_map, MISPLACE_MARGIN)
                    if not sure and where.get(dest) is not None and mis is None:
                        # (2026-12-16: never while the board cameras read the piece on a square next to dest: that is the board cameras
                        # saying where it is, and the wrist never overrules them; the piece is put right instead, below)
                        # 2026-12-10 (game1210n, Rb8 confirmed 163 s after the release): the board cameras read no rook on a8 or b8
                        # (the far corner), so a8b8, a8c8, a8a7 and 'nothing moved' tied (30.00 each) for 160 s, while the wrist
                        # camera's post-release look had seen the rook on b8 (4 / 6 mm off its centre). A tie the board cameras cannot
                        # break is broken by the wrist: taken when no other reading (nothing moved, any other move) explains the board
                        # better (offline at that position: unread corner -> taken; rook read on b8 -> taken either way; rook still
                        # read on a8 -> NOT taken: the wrist never overrules the board cameras). 3 fresh reads in a row, as always.
                        if cw <= min(still, other_mv) + 0.01:
                            sure = True
                            if streak == 0:
                                say(f"  {want.uci()}: the board cameras cannot tell it from nothing moved ({cw:.2f} vs {still:.2f}); the wrist "
                                    f"camera saw the piece on {dest} after the release: taken")
                    if not sure:
                        # 2026-12-10 (game1210e stalled here): the person replied before this check finished (the arm's Nxg5, then
                        # their Nf3xg5). The arm's move AND one reply explain the board better than any single move from b: confirmed;
                        # the person's move is then read from the position after `want` as usual.
                        b_after = b.copy(stack=False)
                        b_after.push(want)
                        ranked2 = BS.rank_positions(fused, b_after.fen())
                        one_ply = min(c for c, m, _ in ranked)
                        if ranked2 and ranked2[0][1] is not None and one_ply - ranked2[0][0] >= 1.0:
                            sure, best_cost = True, ranked2[0][0]
                            if streak == 0:
                                say(f"  {want.uci()} is on the board and the person already replied ({ranked2[0][1]})")
                else:
                    # 2026-12-10: only moves with a piece of the mover's colour READ on their destination are candidates. game1210o took
                    # Nxf6+ (the person had played Rad1) from reads that held nothing on f6; game1210p held the person's Qc1 for 80+ s
                    # because Qxa4 came within the margin (0.99 vs 0.14) only by the black bishop on a4 not being read. A move explained
                    # by what is MISSING from the read neither wins nor blocks (offline on both reads: Rad1 and Qc1 taken, Nxf6+ and
                    # Qxa4 not candidates, an empty read decides nothing)
                    mover_up = b.turn == chess.WHITE
                    moves = [(c, m) for c, m, _ in ranked if m is not None
                             and ((fused.get(m[2:4]) or (None,))[0] or "").isupper() == mover_up and fused.get(m[2:4]) is not None]
                    if moves:
                        best_cost, bm = moves[0]
                        best = chess.Move.from_uci(bm)
                        second = moves[1][0] if len(moves) > 1 else float("inf")
                        sure = still - best_cost >= SVC_MARGIN and second - best_cost >= SVC_MARGIN
                    else:
                        best, best_cost, sure = None, float("inf"), False
                if not sure and mis is not None and HOME.get("t") is not None and frames_since(st, HOME["t"] + 0.3):
                    # USER 2026-12-16: the arm's piece read on a square next to its destination, on 3 fresh reads in a row from frames
                    # taken with the arm at home: the caller (auto_confirm) sends the arm to put it right (fix_misplaced)
                    mstreak, mlast = (mstreak + 1 if mis[0] == mlast else 1), mis[0]
                    if mstreak >= 3:
                        say(f"  {want.uci()}: the board cameras read the piece on {mis[0]}, next to {dest} ({mis[1]:.2f}, against {mis[2]:.2f} "
                            f"for it on {dest}), on 3 fresh reads in a row: the arm puts it right")
                        return Misplaced(mis[0])
                else:
                    mstreak, mlast = 0, None
                if want is not None:             # 2026-12-10 (Nb7 took 43 s with the wrist's sighting at hand): each fresh read, for the log
                    say(f"  confirm read {last_n}: {want.uci()} {cw:.2f}, nothing moved {still:.2f}, best other move {other_mv:.2f}"
                        f"{'; the wrist saw it' if where.get(dest) is not None else ''}{'; sure' if sure else ''}")
                    # USER 2026-12-16 (game1216n: the king fell out of the jaw back onto h2; 'nothing moved' 0.07 against 2.07 for Kg3 on
                    # every read for 20 min): the move is not on the board. Only frames taken with the arm at home count, and only
                    # CL_NOTMADE_S after it got there (a read of the arm itself over the board never decides it)
                    home_t = HOME.get("t")
                    if (notmade and NOTMADE_S > 0 and not sure and home_t is not None and frames_since(st, home_t + 0.3)
                            and still + 1.0 <= cw and still + 0.5 <= other_mv):
                        # 2026-12-17 (game1217a: the side camera had no grid and the overhead alone read the queen on neither b3 nor b7;
                        # 468 s later the arm went to b3 for a queen that stood on b7): not made only when BOTH cameras found the grid,
                        # each holds enough pieces and each alone reads nothing moved; else the move is kept in doubt and the reason logged
                        agree, why_no = (True, "") if not NOTMADE_GUARD else cams_agree_not_made(st, b, want.uci(), BS.rank_positions)
                        if not agree:
                            nstreak = 0
                            if time.monotonic() - t_nm > 60:
                                t_nm = time.monotonic()
                                say(f"  {want.uci()}: nothing moved reads, but not taken as 'not made': {why_no}")
                        else:
                            nstreak += 1
                        if nstreak >= 3 and time.time() - home_t >= NOTMADE_S:
                            return NotMade(f"nothing moved {still:.2f} against {cw:.2f} for {want.uci()} on {nstreak} fresh reads, "
                                           f"{time.time() - home_t:.0f} s after the arm got home")
                    else:
                        nstreak = 0
                    if (notmade and not sure and nstreak == 0 and trust_placed(PLACED, dest, home_t, time.time(), NOTMADE_TRUST_S)
                            and frames_since(st, home_t + 0.3)):
                        say(f"  {want.uci()}: the wrist's place loop released the piece on {dest}, and the board cameras have not agreed in "
                            f"{time.time() - home_t:.0f} s that it is not there: the move is kept (doubt logged, not replanned)")
                        return want
                streak = (streak + 1) if (sure and best == last) else (1 if sure else 0)
                last = best if sure else None
                if streak >= 3:
                    return best
                if time.monotonic() - t_said > 75:
                    t_said = time.monotonic()
                    if want is not None:
                        speak(f"I am still waiting to see {spoken(GOAL.get('san', ''))} on the board.")
                    say(f"  watching (service) {round(time.monotonic() - t0)} s: best {best} {best_cost:.2f}, nothing moved {still:.2f}")

        NOTMADE_S = float(os.environ.get("CL_NOTMADE_S", "10"))          # USER 2026-12-16: 'nothing moved' this long after the arm got home = not made (0: off)
        NOTMADE_GUARD = os.environ.get("CL_NOTMADE_GUARD", "1") != "0"    # 2026-12-17: 'not made' only when BOTH board cameras (grid, enough pieces) agree (0: off)
        NOTMADE_TRUST_S = float(os.environ.get("CL_NOTMADE_TRUST_S", "90"))  # 2026-12-17: the wrist placed it and no camera pair says otherwise: kept after this long (0: off)
        NOTMADE_TRIES = int(os.environ.get("CL_NOTMADE_TRIES", "2"))      # the arm makes a not-made move again at most this often per position
        WATCH_EARLY = os.environ.get("CL_WATCH_EARLY", "0") == "1"        # USER 2026-12-16: watch for the person's reply from the confirmation on
        NEXT = {}                                # the early watch of the person's reply (early_confirm): key (FEN after the arm's move), ev, res, cancel
        SVC_MARGIN = float(os.environ.get("CL_SVC_MARGIN", "1.5"))      # 2026-12-10: one camera reading (side: no grid) gave d2d4 a 1.44 margin: the game waited forever
        RECHECK_MARGIN = float(os.environ.get("CL_RECHECK_MARGIN", "1.0"))
        MISPLACE_ON = os.environ.get("CL_FIX_MISPLACED", "1") == "1"        # USER 2026-12-16: put a misplaced piece right (CL_FIX_MISPLACED=0: off)
        MISPLACE_MARGIN = float(os.environ.get("CL_MISPLACE_MARGIN", "1.0"))
        MISPLACE_TRIES = int(os.environ.get("CL_MISPLACE_TRIES", "2"))
        PLACED = {}                              # {"dest", "ok"}: the wrist's place loop released this move's piece on dest (cleared per move)
        HOME = {"t": None}                       # when the arm was last known at home (auto_confirm): the misplaced check reads only later frames

        def recheck_on():
            """USER 2026-12-16: the re-check after a missed grasp (needs the board-state service; never in the twin). CL_RECHECK=0: off."""
            return a.cmd != "dry" and bool(getattr(a, "board_state", None)) and os.environ.get("CL_RECHECK", "1") == "1"

        def board_reads(b, n=3, timeout=45.0):
            """n fresh reads of the board-state service, each written 1.5 s or more after this call (the arm has gone home: none of their
            frames saw it over the board), each holding 3/4 or more of the pieces of `b`. -> [fused]; fewer on a timeout or the stop file."""
            path, t_call, t0 = Path(a.board_state), time.time(), time.monotonic()
            out, last_n = [], None
            while len(out) < n and time.monotonic() - t0 < timeout and not os.path.exists(STOP_FILE):
                try:
                    st = json.loads(path.read_text())
                except Exception:  # noqa: BLE001
                    st = {}
                if not st.get("ok") or st.get("n") == last_n or float(st.get("t", 0)) < t_call + 1.5:
                    time.sleep(0.5)
                    continue
                last_n = st.get("n")
                # uv: where each base stands (the service's positions, 2026-12-16; None from a service without them)
                fused = {q: (v["letter"], v["score"], v.get("votes"), v.get("uv")) for q, v in st["fused"].items()}
                if len(fused) >= 0.75 * len(b.piece_map()):
                    out.append(fused)
            return out

        def recheck_after_miss(b, mv, prog):
            """USER 2026-12-16 at the rig: "When the robot fails to grasp a piece, it should re-evaluate the global board positioning
            first". game1216g: the board cameras had read the person's Nh4 as Nf4 (from 12:00 on both of them saw the knight on h4, and so
            did the wrist on every hover), the engine answered Bxf4, and the arm closed six times on an empty f4. After a missed grasp,
            with the arm home and no hop of the move made: three fresh reads of the whole board; a different last move of the person's
            that explains every read by RECHECK_MARGIN (CL_RECHECK_MARGIN, default 1.0) or more replaces the recorded one, in `b` and in
            the record. -> what was corrected (the engine then thinks again), or None (the board agrees: the arm tries again)."""
            import chess
            if not recheck_on() or prog.get("done") or prog.get("held"):
                return None
            sys.path.insert(0, os.path.expanduser("~/Desktop/chess/run_logs/board_state"))
            import board_state as BS
            say("  RE-CHECK after the missed grasp: the board cameras read the whole board (the arm is home)")
            reads = board_reads(b)
            if len(reads) < 3:
                say(f"  re-check: {len(reads)} clear read(s) of the board in 45 s; the arm tries again")
                return None
            best, line = misread_last_move(b, reads, BS.rank_positions, RECHECK_MARGIN)
            say(f"  re-check: {line}")
            if best is not None and a.engine_both:
                # self-play: the last move was the arm's own, chosen by the engine and confirmed on the board; never a misread one
                say("  re-check: the last move was the arm's own (--engine-both): the record stays")
                best = None
            if best is None:
                # 2026-12-16 (game1216l): the piece the arm missed may have been pushed; the next try hovers over where the board cameras
                # see it (where[x], the hop's prior), not over its square's center, and its wrist looks search around that spot
                hop_ = hops_of(b, mv)[prog.get("done", 0)]
                xy, line_ = prior_after_miss(hop_, reads, R.w.s, R.hinge, float(os.environ.get("CL_FIND_SQ", "1.5")))
                if xy is not None:
                    where[hop_[1]] = xy
                say(f"  re-check: {line_}")
                say("  re-check: the board agrees with the game; the arm tries again")
                return None
            b0 = b.copy()
            old = b0.pop()
            new = chess.Move.from_uci(best)
            old_san, new_san = b0.san(old), b0.san(new)
            for q in set(around(b0, old)[0]) | set(around(b0, new)[0]):
                where.pop(q, None)
            b.pop()
            b.push(new)
            row_ = next((r for r in reversed(rows) if r.get("uci") == old.uci()), None)
            if row_ is not None:
                row_.update(san=new_san, uci=new.uci(), corrected_from=old_san, corrected_why=line)
            say(f"  re-check: the person played {new_san}, not {old_san}: corrected; the engine thinks again")
            speak(f"I misread your move. You played {spoken(new_san)}.", kind="player_move")
            mike_status("thinking", f"I misread the player's move: it was {new_san}, not {old_san}. Thinking again.")
            return f"the person's last move was {new_san}, read as {old_san}"

        def auto_pause(msg, choices="Enter when done"):
            """--engine replaces every keyboard pause: say what is needed, then watch the board until it is done."""
            say(f"PAUSE (--engine, no keyboard): {msg}")
            mike_status("help", "I'm stuck: waiting for the player to help at the board.")
            m = msg.lower()
            if "enter opens the jaw" in m:
                speak("Please hold the piece in my gripper. It opens in ten seconds.")
                time.sleep(10)
                return ""
            if "your hand finishes this hop:" in m:   # hand_over: one hop by hand, then the arm goes on with the move (12-08)
                task = msg.split("hop:", 1)[1].split(";")[0].strip()
                speak(f"Please {task}. Then hands clear: I go on in twenty seconds.")
                time.sleep(20)
                return ""
            if GOAL.get("mv") is not None and ("by hand" in m or "put it right" in m or "promotion" in m):
                speak("Please check my last move on the board." if "put it right" in m else f"Please make my move for me: {spoken(GOAL['san'])}.")
                got = watch_move(GOAL["board"], want=GOAL["mv"])
                return "q" if got is None else ""
            speak("I need help at the board.")
            time.sleep(20)
            return ""

        EARLY = {}                               # the confirmation started at the release (early_confirm), read by auto_confirm

        def early_confirm(b, mv):
            """2026-12-10 (user): confirm the arm's move with the board-state service from the moment the piece is released, WHILE the arm
            drives home, so a quick reply by the person never finds the game still checking. Runs watch_service(b, want=mv) in a thread;
            auto_confirm takes its result. Engine games with the service only; any failure falls back to the old confirm after go-home."""
            EARLY.clear()
            if a.cmd == "dry" or a.engine is None or not getattr(a, "board_state", None):
                return
            try:
                import threading
                res, done = {}, threading.Event()
                after_ = b.copy()
                after_.push(mv)
                human_ = person_side(a.engine_both, a.human_white)

                def run():
                    got_ = None
                    try:
                        got_ = res["got"] = watch_service(b.copy(), want=mv)
                    except Exception as ex:  # noqa: BLE001
                        res["err"] = ex
                    nxt_ = None
                    if WATCH_EARLY and type(got_) is chess.Move and not after_.is_game_over() and after_.turn == human_:
                        # USER 2026-12-16 ("during that time the 2 overhead cameras should already be watching and deciding, hey, did we
                        # detect the next move?"): the person's reply is watched from the moment the arm's move is confirmed; the way
                        # home stops when it is seen (early_stop_when) and engine_game takes it (take_next). Set up BEFORE `done`, so the
                        # person's turn never starts a second watch next to this one.
                        nxt_ = dict(key=after_.fen(), ev=threading.Event(), res={}, cancel=threading.Event(), t0=time.monotonic())
                        NEXT.clear()
                        NEXT.update(nxt_)
                    done.set()
                    if nxt_ is not None:
                        try:
                            nxt_["res"]["mv"] = watch_service(after_, cancel=nxt_["cancel"])
                        except Exception as ex:  # noqa: BLE001
                            nxt_["res"]["err"] = ex
                        finally:
                            nxt_["ev"].set()
                t = threading.Thread(target=run, name="early-confirm", daemon=True)
                t.start()
                EARLY.update(key=(b.fen(), mv.uci()), t=t, res=res, done=done, t0=time.monotonic())
                say(f"  confirming {b.san(mv)} with the board-state service from the release (the arm drives home meanwhile)")
            except Exception as ex:  # noqa: BLE001
                EARLY.clear()
                say(f"  early confirmation not started ({ex}); confirming after go-home")

        def fix_misplaced(b, mv, z, k):
            """USER 2026-12-16 ("detect scenarios like this and correct it. We literally have our closed loop planner to precisely
            determine it and it should've placed it on the correct square"): the board cameras read the arm's piece on z, next to its
            destination. The arm takes it again from z (the wrist finds it there, as in any pick) and sets it on its square, then goes
            home. -> True when the piece was set down."""
            after = b.copy()
            after.push(mv)
            dest = chess.square_name(mv.to_square)
            pc = after.piece_at(mv.to_square)
            typ = chess.piece_name(pc.piece_type)
            bz = after.copy(stack=False)
            bz.remove_piece_at(mv.to_square)
            bz.set_piece_at(chess.parse_square(z), pc)
            speak(f"My {typ} is not on {dest}. I am putting it right.")
            mike_status("moving", f"My {typ} landed next to {dest}; my arm is putting it on {dest}.", san=GOAL.get("san"))
            say(f"  put right ({k + 1} of {MISPLACE_TRIES}): the {typ} from {z} to {dest}")
            t0 = time.monotonic()
            try:
                res = RR.hop(a, R, bz, z, dest, P=P[typ], prior=None, from_here=False, live=a.cmd == "play", crowd=True,
                             z_tall=tallest(bz, but=(z,)), log_name=f"loop_log_fix_{z}{dest}_{k + 1}.json", read_sq=0.75)
            except Exception as ex:          # a safety stop inside the hop
                r_ = getattr(ex, "hop_res", None) or {}
                if hard_stop(ex):
                    raise
                say(f"  put right: stopped at {r_.get('stage')} ({type(ex).__name__}: {ex})")
                if r_.get("stage") in HELD and RR.jaw_holds(a, R, r_.get("close_deg", P[typ]["close_deg"]))[0] is not False:
                    s.go_home(bz)                # the piece in the jaw: home with it, never opened over the board
                    give_up_piece(f"{typ} of {z}", "at its rest pose, off the board")
                    pause(f"put the {typ} on {dest}, hands clear.", "Enter when done")
                else:
                    s.go_home(after if r_.get("stage") in ("released", "done") else bz)
                HOME["t"] = time.time()
                return False
            post = res.get("post") or {}
            say(f"  put right: {'done' if res['ok'] else 'STOPPED at ' + str(res['stage']) + ': ' + str(res['why'])} in "
                f"{time.monotonic() - t0:.1f} s" + (f"; seen {post['seen_err_mm']} mm from the center" if post.get("seen_err_mm") is not None else ""))
            where.pop(z, None)
            if post.get("seen_xy") is not None:
                where[dest] = np.asarray(post["seen_xy"], float)
            done = bool(res["ok"]) or res["stage"] == "released"
            s.go_home(after if done else bz)
            HOME["t"] = time.time()
            return done

        def auto_confirm(b, mv):
            """The arm's move, confirmed by the board-state service within 30 s; otherwise said out loud and watched until it is. A piece
            the board cameras read next to its square is put right by the arm (fix_misplaced, at most MISPLACE_TRIES times)."""
            GOAL.update(board=b.copy(), mv=mv, san=b.san(mv))
            if a.cmd == "dry":                   # the twin's move never reaches the real board
                return ""
            HOME["t"] = time.time()              # the arm is home whenever this runs (arm_move went home)
            got = None
            if EARLY.get("key") == (b.fen(), mv.uci()):
                res, done, t0 = EARLY["res"], EARLY["done"], EARLY["t0"]
                EARLY.clear()
                done.wait()                      # the confirmation's answer (the thread may go on to watch the person's reply)
                if "err" not in res:
                    got = res.get("got")
                    if got is None:
                        say(f"  {GOAL['san']}: stopped (the stop file) while confirming it")
                        return "q"
                    if not isinstance(got, (Misplaced, NotMade)):
                        say(f"  {GOAL['san']} confirmed {time.monotonic() - t0:.1f} s after the release")
                        return ""
                else:
                    say(f"  the early confirmation failed ({res['err']}); confirming again")
            if got is None:
                say(f"  confirming {GOAL['san']} with the board-state service")
                got = watch_service(b, want=mv)
            if isinstance(got, NotMade):
                n_ = GOAL.setdefault("notmade", {}).get(b.fen(), 0)
                if n_ < NOTMADE_TRIES:
                    GOAL["notmade"][b.fen()] = n_ + 1
                    typ_ = chess.piece_name(b.piece_at(mv.from_square).piece_type)
                    say(f"  {GOAL['san']}: not on the board ({got}): the arm makes its move again ({n_ + 1} of {NOTMADE_TRIES})")
                    speak(f"My {typ_} is still on {chess.square_name(mv.from_square)}. I am making my move again.")
                    mike_status("retry", f"{GOAL['san']} is not on the board: my {typ_} is back on {chess.square_name(mv.from_square)}; my arm makes "
                                         f"the move again.", san=GOAL.get("san"))
                    raise MoveNotMade(str(got))
                say(f"  {GOAL['san']}: still not on the board after {NOTMADE_TRIES} new tries: waiting until it is")
                got = watch_service(b, want=mv, notmade=False)
            for k in range(MISPLACE_TRIES):
                if not isinstance(got, Misplaced) or not fix_misplaced(b, mv, str(got), k):
                    break
                say(f"  confirming {GOAL['san']} again after putting it right")
                got = watch_service(b, want=mv)
            if isinstance(got, Misplaced):
                say(f"  {GOAL['san']}: the piece is still read on {got}: waiting for the board cameras to see it on its square")
                got = watch_service(b, want=mv, fix=False)
            return "q" if got is None else ""

        def engine_game():
            from real.play import find_engine, open_engine
            eng, desc = open_engine(find_engine(None if a.engine == "stockfish" else a.engine), a.elo)
            human = person_side(a.engine_both, a.human_white)     # None: self-play, no turn is a person's
            globals()["pause"] = auto_pause      # arm_move / give_up_piece ask through pause(): no keyboard in this mode
            if os.environ.get("CL_MIKE", "0") == "1" and "api" not in MIKE:
                try:
                    from mike_api import MikeAPI
                    port = int(os.environ.get("CL_MIKE_PORT", "8765"))
                    MIKE["api"] = MikeAPI(engine_path=str(find_engine(None if a.engine == "stockfish" else a.engine)))
                    MIKE["api"].start(host="127.0.0.1", port=port)
                    MIKE["ev"] = {}
                    t_m = time.monotonic()             # Mike retries every few seconds: wait for him, so he says the first line too
                    while not MIKE["api"].connected() and time.monotonic() - t_m < 20:
                        time.sleep(0.2)
                    say(f"MIKE: berkeley-mike events on http://127.0.0.1:{port}/events ({MIKE['api'].connected()} connected after "
                        f"{time.monotonic() - t_m:.1f} s)")
                except Exception as ex_m:  # noqa: BLE001  (no Mike server: the game goes on, silent; see the log)
                    MIKE.pop("api", None)
                    say(f"MIKE: not started ({type(ex_m).__name__}: {ex_m}); nothing is said out loud (CL_MIKE=1: never spd-say)")

            def mike_eval(b_):
                ev = MIKE["ev"]
                if b_.fen() not in ev:
                    ev[b_.fen()] = MIKE["api"].eval_sync(b_.fen()) or {}
                return ev[b_.fen()]

            def mike_move(b_, mv_, by, think_s=None):
                """One 'move' event for Mike (CHESSBOT_INTEGRATION.md 3): White-POV evals before/after, the board after it."""
                if "api" not in MIKE:
                    return
                try:
                    after_ = b_.copy()
                    after_.push(mv_)
                    e0, e1 = mike_eval(b_), mike_eval(after_)
                    MIKE["api"].publish({"type": "move", "by": by, "san": b_.san(mv_), "fen_after": after_.fen(),
                                         "eval_cp_before": e0.get("eval_cp"), "eval_cp_after": e1.get("eval_cp"),
                                         "mate_in_after": e1.get("mate_in"), "best_san_before": e0.get("best_move"),
                                         "think_s": None if think_s is None else round(think_s, 1)})
                except Exception as ex_m:  # noqa: BLE001
                    say(f"  MIKE: move event not sent ({type(ex_m).__name__}: {ex_m})")

            if "api" in MIKE:
                MIKE["api"].publish({"type": "game_start", "player_color": "white" if human == chess.WHITE else "black",
                                     "fen": board.fen()})
            # 2026-12-10 (game1210r: the user's "end the game" came while the relaunch started; this line deleted that stop file and
            # the arm left home for Bxd1): only a stop file older than the launch is a leftover; a newer one ends the game at the first
            # check below, before the engine's first move (CL_LAUNCH_T: run_game.sh, before its countdown; else this process's start)
            if os.path.exists(STOP_FILE) and os.path.getmtime(STOP_FILE) < float(os.environ.get("CL_LAUNCH_T") or T_IMPORT):
                os.remove(STOP_FILE)
            say(f"ENGINE: {desc}, {a.think:g} s a move. The arm makes BOTH sides' moves (self-play); hands off the board. Stop: touch {STOP_FILE}"
                if human is None else
                f"ENGINE: {desc}, {a.think:g} s a move. The person plays {'White' if human else 'Black'} on the board; the overhead "
                f"camera reads the moves, nobody types. Stop: touch {STOP_FILE}")
            fresh = board.board_fen() == chess.Board().board_fen()   # a relaunch from a game in progress goes on (2026-12-10: Mike heard "Let's play")
            speak(("Let's play" if fresh else "Back to the game") + ". I play both sides. Hands off the board, please." if human is None else
                  ("Let's play" if fresh else "Back to the game") + f". You are {'white' if human else 'black'}. "
                  + ("Your move." if board.turn == human else ("I move first." if fresh else "My move.")))
            def start_check():
                """Before the first move, the board must hold the game's position (start_verdict; 2026-12-16, game1216m). Judged on the
                board-state service's fresh reads of frames this run took: 2 in a row that match -> True. 3 in a row that do not
                hold the game: it says which squares differ (then every 30 s) and starts by itself once 2 reads in a row match.
                No usable read (no service, no grid on either camera) for CL_START_WAIT_S (60) s and no mismatch seen: the check is
                skipped and the game starts, as before the check existed. -> False: the stop file. CL_START_CHECK=0: off."""
                path, wait_s = Path(a.board_state), float(os.environ.get("CL_START_WAIT_S", "60"))
                person = board.turn == human
                last_n, good, bad, t0, t_said, said = None, 0, 0, time.monotonic(), 0.0, None
                while True:
                    if os.path.exists(STOP_FILE):
                        return False
                    try:
                        st = json.loads(path.read_text())
                    except Exception:  # noqa: BLE001
                        st = {}
                    if not st.get("ok") or st.get("n") == last_n or not st.get("per_cam") or not frames_since(st, T_IMPORT):
                        if said is None and time.monotonic() - t0 > wait_s:
                            say(f"BOARD CHECK skipped: no usable read of the board in {wait_s:.0f} s ({st.get('why') or 'no fresh read'}); "
                                f"the game starts without it")
                            return True
                        time.sleep(0.5)
                        continue
                    last_n = st.get("n")
                    fused = {q: (v["letter"], v["score"]) for q, v in st["fused"].items()}
                    verdict, uci, extra, missing = start_verdict(fused, board.fen(), person_to_move=person)
                    good, bad = (good + 1, 0) if verdict == "match" else (0, bad + 1)
                    if good >= 2:
                        say("BOARD CHECK: the board holds the game's position"
                            + (f" after the person's {uci}" if uci else "")
                            + (f" (differences within the cameras' error: {start_words(extra, missing)})" if extra or missing else "")
                            + ("; the game starts" if said is None else f"; it differed for {time.monotonic() - t0:.0f} s; the game starts"))
                        return True
                    words = start_words(extra, missing)
                    if bad >= 3 and (said is None or time.monotonic() - t_said > 30):
                        if said is None:
                            speak("The board does not match the game. Please set up the position.")
                        say(f"BOARD CHECK: the board does NOT hold the game's position ({board.fen()}): {words}. Waiting; the game "
                            f"starts by itself once it matches. (Stop: touch {STOP_FILE}; off: CL_START_CHECK=0)")
                        said, t_said = words, time.monotonic()
                    time.sleep(0.5)

            ply = len(board.move_stack)
            start_ok = not (a.board_state and os.environ.get("CL_START_CHECK", "1") == "1" and not a.resume_hops)
            try:
                while over(board, a.engine_both) is None and ply < a.from_ply + a.max_plies:
                    if os.path.exists(STOP_FILE):
                        say("STOPPED: the stop file")
                        break
                    if not start_ok:
                        start_ok = start_check()
                        if not start_ok:
                            say("STOPPED while waiting for the board to match the game's position")
                            break
                    if board.turn == human:
                        t0 = time.monotonic()
                        say(f"YOUR MOVE ({'White' if human else 'Black'}, move {board.fullmove_number}): watching the board")
                        mike_status("waiting", "The player's turn: I'm watching the board for their move.")
                        mv = take_next(board)
                        if mv is None:
                            say("STOPPED while waiting for the person's move")
                            break
                        san = board.san(mv)
                        say(f"PLY {ply} {san}: yours, seen on the board after {time.monotonic() - t0:.0f} s")
                        speak(f"You played {spoken(san)}.", kind="player_move")
                        mike_move(board, mv, "player", think_s=time.monotonic() - t0)
                        rows.append(dict(ply=ply, san=san, uci=mv.uci(), by="human"))
                        for q in around(board, mv)[0]:
                            where.pop(q, None)
                        board.push(mv)
                        ply += 1
                        save()
                        continue
                    if not cool():
                        say(f"STOPPED before ply {ply}: the arm is hot")
                        break
                    mike_status("thinking", "My turn: thinking about my move.")
                    forced = GOAL.setdefault("forced", [m.strip() for m in a.robot_moves.split(",") if m.strip()])
                    mv = chess.Move.from_uci(forced.pop(0)) if forced else None
                    if mv is not None and mv not in board.legal_moves:
                        say(f"  --robot-moves {mv.uci()} is not legal here: the engine chooses")
                        mv = None
                    mv = mv or eng.play(board, chess.engine.Limit(time=a.think)).move
                    san = board.san(mv)
                    after = board.copy()
                    after.push(mv)
                    GOAL.update(board=board.copy(), mv=mv, san=san)
                    say(f"ENGINE plays {san} ({mv.uci()})")
                    speak(spoken(san), kind="robot_move")
                    mike_status("decided", f"I'm playing {san}: {mike_words(board, mv)}. My arm is making the move now.", san=san, uci=mv.uci())
                    t0 = time.monotonic()
                    row = dict(ply=ply, san=san, uci=mv.uci(), tries=1)
                    try:
                        # 12-08 (Jack: "I will not move a single move by hand"): a move that fails with a safety stop is tried
                        # again with the arm, twice, before anyone is asked. The tries share `prog` (arm_move): a retry goes on from
                        # the hop that stopped, never takes again a piece an earlier try has moved, and a piece the stop left in the
                        # jaw is carried on from where the arm holds it (no trip home, the jaw never opens over the board); on the
                        # last try it is handed over at home instead (12-08, stockfish13: the retry went home with the c4 pawn in the
                        # jaw and came back to pick it from c4)
                        prog = {}
                        if a.resume_hops and not GOAL.get("resumed"):
                            # 2026-12-16 (user "No" to moving the castle's rook by hand): the first move goes on after its done hops
                            GOAL["resumed"] = True
                            n_h = len(hops_of(board, mv))
                            if not 0 < a.resume_hops < n_h:
                                raise SystemExit(f"--resume-hops {a.resume_hops}: {san} has {n_h} hop(s)")
                            prog["done"] = a.resume_hops
                            say(f"  --resume-hops {a.resume_hops}: hop(s) 1-{a.resume_hops} of {san} were made before this run; "
                                f"going on from hop {a.resume_hops + 1}")
                        # 2026-12-10 (user: "please for any move that fails from now on. just auto retry after going back to home"):
                        # CL_MAX_TRIES tries (was 3), and a hop that stopped without raising comes up here too (RetryAbort)
                        tries = max(1, int(os.environ.get("CL_MAX_TRIES", "10")))
                        # 2026-12-16 (game1216c, 10.Re1: "the destination leaves no room ... at most 2.3 mm to a neighbor" against
                        # --nb-min-mm 2.5, the same plan on every try; the user will not make the arm's moves by hand): a refusal for
                        # room among the neighbors makes each retry of this move ask 0.5 mm less (down to 0.5 mm); every move starts
                        # from the configured value again
                        a.nb_min_mm = GOAL.setdefault("nb_min0", a.nb_min_mm)
                        # USER 2026-12-16 ("When the robot fails to grasp a piece, it should re-evaluate the global board positioning
                        # first"): a missed grasp of this move is not taken again in place until the arm has gone home and the board
                        # cameras have read the whole board again (recheck_after_miss, below); after a re-check that agrees, in place again
                        a.miss_home_first = recheck_on()
                        # 2026-12-16 (game1216l): a try after a missed grasp of this move never closes blind on the piece's old spot
                        # (run_real.hop: ctrl.after_miss); its pick looks for the piece 1.5 squares around (CL_FIND_SQ)
                        a.missed_before = False
                        PLACED.clear()
                        for k in range(tries):
                            try:
                                ans, took = arm_move(board, mv, san, row, prog, retry_follows=k < tries - 1)
                                break
                            except Exception as ex_try:  # noqa: BLE001
                                why_try = f"{type(ex_try).__name__}: {ex_try}"
                                if k == tries - 1 or "Abort" not in type(ex_try).__name__ or "E-STOP" in why_try or os.path.exists(STOP_FILE):
                                    raise                # an e-stop (or the stop file) is never retried (12-08: a Ctrl-C was taken as a stall)
                                held = prog.get("held")
                                # (game1216d, 15.Rxe7: the rook set down 7 mm toward the queen on d1 kept -0.6 mm on every heading,
                                # under any 0.5 mm floor): the next try asks just under the best this try found, down to
                                # CL_NB_FLOOR_MM (default -4: a model overlap of 4 mm, about the arm's own error; the same move then
                                # needed -3.1 mm: a level grip at e1 (-1.2 mm) cannot be held at e7, which the arm reaches only
                                # pitched ~44 deg, and that pitch keeps -3.1 mm at e1). 0.5 mm steps, not one jump: a lower margin
                                # accepts the first holdable orientation before the planner tries the larger tilts
                                nb_floor = float(os.environ.get("CL_NB_FLOOR_MM", "-4"))
                                if ("leaves no room" in why_try or "no jaw heading clears the neighbours" in why_try) and a.nb_min_mm > nb_floor:
                                    got = re.search(r"(?:keeps|at most) (-?\d+(?:\.\d+)?) mm", why_try)
                                    a.nb_min_mm = max(nb_floor, a.nb_min_mm - 0.5 if got is None else min(a.nb_min_mm - 0.5, float(got.group(1)) - 0.2))
                                    say(f"  too little room among the neighbors: the next try asks {a.nb_min_mm:g} mm of them "
                                        f"(--nb-min-mm {GOAL['nb_min0']:g})")
                                say(f"PLY {ply} {san}: try {k + 1} stopped ({type(ex_try).__name__}: {ex_try}); "
                                    + (f"the {held['what']} stays in the jaw: carried on from where the arm holds it" if held else
                                       "home, then again" + (f" from hop {prog['done'] + 1} (the hops before it are done)" if prog.get("done") else "")))
                                speak("I stopped. I keep the piece and carry it on." if held else f"I stopped. Trying {spoken(san)} again.")
                                mike_status("retry", f"My arm stopped partway through {san}; " + ("it still holds the piece and carries on." if held else
                                            "it goes back and tries again."), san=san)
                                if not held:
                                    s.go_home(board)
                                    if not cool():       # motor protection between tries (cool() parks the arm up to 30 min)
                                        raise
                                    if any(w_ in why_try for w_ in ("grasp missed", "jaw closed on nothing", "after a missed grasp", "no piece seen on the square")):
                                        a.missed_before = True
                                        fixed = recheck_after_miss(board, mv, prog)
                                        if fixed is not None:
                                            raise PositionFixed(fixed)
                                        a.miss_home_first = False    # the board agrees: this move's later misses are taken again in place
                                row["tries"] = k + 2
                        row.update(done=True, seconds=round(time.monotonic() - t0, 1))
                        say(f"PLY {ply} {san}: {row.get('by')} in {row['seconds']} s (try {row.get('tries', 1)})" + (f"; {row['why']}" if row.get("why") else ""))
                        if ans == "q":
                            break
                        if row.get("by") != "hand" and a.board_state:
                            if auto_confirm(board, mv) == "q":
                                # 2026-12-16 (game1216e: the stop file came while the board cameras confirmed Rxe7; the record and
                                # the final FEN left out the arm's finished move, so a relaunch from that FEN would have sent the
                                # arm for the rook on e1 again): a move the arm made stays in the record when the game stops here
                                rows.append(row)
                                board.push(mv)
                                save()
                                break
                        elif row.get("by") != "hand":
                            moved, near = around(board, mv)
                            probs = read_check(after, near=near)
                            # 12-08 (first game: the overhead put the black e5 pawn, 5 mm toward White, on e4, over White's pawn, and the
                            # game waited for a board that was right): the wrist camera's own look after each release is the better witness
                            # for the moved squares, and a colour-only disagreement next door is the overhead blending two pieces; a piece
                            # knocked over next door still shows as missing or extra and still stops the game
                            seen_ok = [h for h in row.get("hops", []) if h.get("to") not in (None, "table")]
                            wrist_ok = bool(seen_ok) and all(h.get("seen_err_mm") is not None and float(np.hypot(*h["seen_err_mm"])) <= 12.0
                                                             for h in seen_ok)
                            probs = [p_ for p_ in probs if "looks" not in p_ and not (wrist_ok and p_.split(":")[0] in moved)]
                            if wrist_ok:
                                # the overhead puts a piece placed a few mm toward White on the next square (b6 read on b5, 12-08): an extra
                                # piece of the mover's colour next to the destination is that piece; a knocked-over neighbour still shows
                                # as missing from its own square and still stops the game
                                col = "white" if board.piece_at(mv.from_square).color == chess.WHITE else "black"
                                dest = mv.to_square
                                nextdoor = {chess.square_name(q) for q in chess.SQUARES if chess.square_distance(q, dest) == 1}
                                probs = [p_ for p_ in probs if not (p_.split(":")[0] in nextdoor and f"a {col} piece seen (expected empty)" in p_)]
                            row["read"] = probs
                            if probs:
                                if auto_pause(f"after ply {ply} {san} the board does not read as expected ({'; '.join(probs[:6])}): put it right.") == "q":
                                    rows.append(row)     # the arm's move is made (see the stop during auto_confirm above)
                                    board.push(mv)
                                    save()
                                    break
                                for q in {p_.split(":")[0] for p_ in probs}:
                                    where.pop(q, None)
                    except MoveNotMade as nm:
                        # USER 2026-12-16: the board cameras read the position before the arm's move (the piece fell back): not
                        # pushed; the engine thinks again and the arm makes its move from the board as it stands
                        say(f"PLY {ply} {san}: not on the board ({nm}): the engine thinks again")
                        for q in around(board, mv)[0]:
                            where.pop(q, None)
                        save()
                        continue
                    except PositionFixed as pf:
                        # the person's last move, corrected from the board cameras (recheck_after_miss): this move of the arm's is not
                        # made; the engine thinks again from the corrected position
                        say(f"PLY {ply} {san}: not made ({pf})")
                        save()
                        continue
                    except Exception as ex:  # noqa: BLE001  (a safety stop, a refused plan: the person makes the move)
                        row.update(done=False, by="hand", why=f"{type(ex).__name__}: {ex}", seconds=round(time.monotonic() - t0, 1))
                        say(f"PLY {ply} {san}: FAILED: {row['why']}")
                        speak("Something went wrong. If my gripper holds a piece, please take it out.")
                        mike_status("failed", f"My arm could not finish {san}: the player has to make it by hand.", san=san)
                        time.sleep(10)
                        try:
                            s.go_home(board)
                        except Exception as ex2:  # noqa: BLE001
                            say(f"  the arm did not go home ({type(ex2).__name__}: {ex2})")
                        if auto_pause(f"make {san} ({mv.uci()}) by hand") == "q":
                            break
                    rows.append(row)
                    save()
                    mike_move(board, mv, "robot")        # once the move is on the board (the arm's or the person's hand)
                    board.push(mv)
                    ply += 1
                o = over(board, a.engine_both)
                if o is not None:
                    res = f"{o.result()} ({o.termination.name.lower().replace('_', ' ')})"
                    say(f"GAME OVER: {res}")
                    if "api" in MIKE:
                        MIKE["api"].publish({"type": "game_over", "reason": o.termination.name.lower().replace("_", " "),
                                             "result": "draw" if o.winner is None else ("player_wins" if o.winner == human else "robot_wins")})
                    speak("Checkmate. Good game." if o.termination == chess.Termination.CHECKMATE else f"Game over. {res}.")
            finally:
                eng.quit()

        if a.engine is not None:
            engine_game()
        stop = False
        for ply in range(a.from_ply, min(len(moves), a.from_ply + a.max_plies)):
            mv = chess.Move.from_uci(moves[ply])
            if a.moves is not None:
                board.turn = board.piece_at(mv.from_square).color
            san = board.san(mv) if board.is_legal(mv) else mv.uci()
            after = board.copy()
            after.push(mv)
            if a.game is not None and a.human_white and board.turn == chess.WHITE:
                while True:
                    ans = pause(f"your move (White): make {san} ({mv.uci()}) on the board, hands clear.", "Enter when made, q = stop")
                    if ans == "q":
                        break
                    probs = read_check(after, near=around(board, mv)[0])
                    if not probs:
                        say(f"PLY {ply} {san}: made by hand; the board reads right")
                        break
                    say(f"PLY {ply} {san}: the board does not read as expected: {'; '.join(probs[:6])}")
                rows.append(dict(ply=ply, san=san, uci=mv.uci(), by="human"))
                if ans == "q":
                    say(f"STOPPED before pushing ply {ply} {san}")
                    break
                for sq in (mv.from_square, mv.to_square):
                    where.pop(chess.square_name(sq), None)
                board.push(mv)
                continue
            if not cool():
                say(f"STOPPED before ply {ply} {san}: the arm is hot")
                break
            tries, n_taken = 0, len(taken)
            slots_before = set(ledger.occupied()) if ledger is not None else set()
            while True:
                tries += 1
                t0 = time.monotonic()
                row = dict(ply=ply, san=san, uci=mv.uci(), tries=tries)
                took = None
                try:
                    ans, took = arm_move(board, mv, san, row)
                    row.update(done=True, seconds=round(time.monotonic() - t0, 1))
                    say(f"PLY {ply} {san}: {row.get('by')} in {row['seconds']} s (try {tries})" + (f"; {row['why']}" if row.get("why") else ""))
                    if ans == "" and row.get("by") != "hand":
                        probs = read_check(after, near=around(board, mv)[1])
                        row["read"] = probs
                        if probs:
                            ans = pause(f"after ply {ply} {san} the board does not read as expected ({'; '.join(probs[:6])}): put it right.",
                                        "Enter when right, q = stop")
                            for sq in {p.split(":")[0] for p in probs}:      # only what the person may have touched (12-08: every move
                                where.pop(sq, None)                           # paused on the a-file corner and forgot where the arm put its pieces)
                except Exception as ex:  # noqa: BLE001  (a safety stop, a refused plan: the person makes the move, or the arm retries)
                    row.update(done=False, why=f"{type(ex).__name__}: {ex}", seconds=round(time.monotonic() - t0, 1))
                    say(f"PLY {ply} {san}: FAILED (try {tries}): {row['why']}")
                    ans = pause(f"take any piece out of the gripper, then make {san} ({mv.uci()}) by hand; hands clear (the arm then goes home).",
                                "Enter = made by hand, r = retry with the arm, q = stop")
                    try:                         # out of the overhead camera's view before the next read
                        s.go_home(board)
                    except Exception as ex2:  # noqa: BLE001
                        say(f"  the arm did not go home ({type(ex2).__name__}: {ex2}): park it before the next move")
                rows.append(row)
                save()
                if ans == "r":
                    del taken[n_taken:]          # the person put every piece back, the taken one too
                    if ledger is not None:
                        for i_ in sorted(set(ledger.occupied()) - slots_before):
                            ledger.release(i_)       # ... so its table slot is free again
                    continue
                stop = ans == "q"
                break
            if stop:
                say(f"STOPPED before pushing ply {ply} {san} (the board is as before it)")
                break
            board.push(mv)
        arm = [r for r in rows if r.get("by") != "human"]
        n = lambda k: sum(r.get("by") == k for r in arm)        # noqa: E731
        hp = [h for r in arm for h in r.get("hops", [])]
        say(f"GAME: {len(arm)} arm moves in {(time.monotonic() - t_game) / 60:.1f} min: {n('loop')} by the loop, {n('loop+runner') + n('loop+hand')} partly, "
            f"{n('runner')} by the runner's open loop, {n('hand')} by hand, {sum(not r.get('done', True) for r in arm)} failed; "
            f"{sum(h['ok'] for h in hp)} of {len(hp)} hops; {len(rows) - len(arm)} moves by the person; final {board.fen()}")
        save()
    finally:
        try:
            s.go_home(board)
        except Exception as ex:  # noqa: BLE001
            say(f"go home failed: {ex}")
        s.close()


if __name__ == "__main__":
    main()
