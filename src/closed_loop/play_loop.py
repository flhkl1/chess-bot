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
import sys
import time
from pathlib import Path

T_IMPORT = time.time()      # this process's start (the stop file's leftover test, when run_game.sh gave no CL_LAUNCH_T)

import numpy as np

import run_real as RR
from perceive import inv

# The 42 mm board's wooden set. mm: the piece's height, the TCP height of the grasp, the radius there, the widest radius under the
# pads (8 mm below to 6 mm above the grasp); deg: the jaw's closing command (about 4 deg under where the jaw stops on the piece).
# Only the pawn's row has run on the arm with this loop (2026-12-06, 14 of 14 held). Rook, knight, bishop: the grasp heights the
# runner's open-loop test of 12-07 held them at; their heights are the larger of two estimates (the runner still has the plastic
# set's 33 / 40 / 36 mm). Queen and king: measured by the runner's overhead camera on 12-07 (calib/piece_profiles_long.json), and
# the grasp heights its planner held them at that night (above the centre of mass: gripped lower the queen swung in the jaws).
PIECES = {
    "pawn":   dict(h=42, g=16,   r=6,   pad=7,    close=-7),
    "rook":   dict(h=48, g=20,   r=6.5, pad=9,    close=-6),
    "knight": dict(h=53, g=17.5, r=9.5, pad=12.5, close=-2),
    "bishop": dict(h=62, g=22.5, r=6.5, pad=9,    close=-6),
    "queen":  dict(h=81, g=52.5, r=6.9, pad=9.2,  close=-3),
    "king":   dict(h=73, g=55,   r=8.0, pad=8.8,  close=-3),
}
HELD = ("closed", "lifted", "carry", "place")


class RetryAbort(Exception):
    """2026-12-10 (user: "please for any move that fails from now on. just auto retry after going back to home"): a hop that stopped
    without raising (no piece seen from the hover, the grasp missed, a loop limit with the piece in the jaw) goes up as this, and
    engine_game goes home and tries the move again (from the hop that stopped; a piece still in the jaw is carried on). Its name
    holds 'Abort', so it is retried and hard_stop() says no."""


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
        p.add_argument("--robot-moves", default="", help="with --engine: the arm's next moves (UCI, comma-separated) played instead of the engine's choice, in order, each only while legal (12-08, Jack: \"PLEASE PLAY THE Bb4 check\")")
        p.add_argument("--engine", default=None, help="instead of --game / --moves: a live game against Stockfish ('stockfish' = the bundled one, "
                       "or a path). The person's moves are READ with the overhead camera (no keyboard); the arm plays the other side (2026-12-08, Jack)")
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
    import chess
    table = {k: dict(v) for k, v in PIECES.items()}
    if a.pieces:
        for k, v in json.load(open(a.pieces)).items():
            table[k].update(v)
    P = {k: dict(h=v["h"] / 1000, z_g=v["g"] / 1000, r_g=v["r"] / 1000, r_pad=v["pad"] / 1000, open_deg=a.open_deg, close_deg=float(v["close"]))
         for k, v in table.items()}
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
        say("pieces (mm; height, grasp, radius, pad radius; jaw deg): " + "; ".join(f"{k} {v['h']:g} {v['g']:g} {v['r']:g} {v['pad']:g} {v['close']:g}" for k, v in table.items()))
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

        def table_slot(b, victim_sq):
            """Where a taken piece goes: the runner's next free table slot (as Player._to_graveyard chooses it, slots the arm cannot
            reach left out). Call with the twin set up on b (after a hover). -> dict(xy: scene, z: the table there in the board
            frame, idx) or None."""
            L, rk = tw.L, tw.L.robot_of_color(b.turn)
            name, idx = tw.player.sq2name.get(victim_sq), int(tw.w.tray_next[rk])
            while True:
                try:
                    slot = np.asarray(L.tray_slot(rk, idx), float)
                except IndexError:
                    return None
                if name is None or tw.mo.reachable(slot[:2], name):
                    break
                idx += 1
            zB = float((inv(w.T_RB) @ np.r_[np.asarray(tw.from_scene(slot), float), 1.0])[2])
            return dict(xy=slot[:2], z=zB, idx=idx)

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
                    if y is not None:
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
                            shift = shift - err / 1000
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
                early_confirm(b, mv)     # 2026-12-10 user: "verify the move immediately upon capture (even while the arm is going back to home)"
                s.go_home(after)
                row.update(by="loop+hand" if prog.get("hand") else "loop")
                return "", victim
            # the runner's open-loop planner makes the move, or what is left of it (after a taken piece is on the table: the mover's
            # move alone; after the king's hop of a castle: the rook's)
            if a.no_fallback and use_loop:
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
            for sq in touched:
                where.pop(sq, None)
            return "", victim

        # ---- --engine: a live game against Stockfish, nobody at a keyboard (2026-12-08, Jack: "I don't want any input to Claude but
        # it should be entirely in the software (e.g. it detects the board state/pieces) and uses stockfish to make its moves") ----
        GOAL = {}                                # the move an autonomous pause waits for, and the overhead reader (kept between reads)
        MIKE = {}                                # CL_MIKE=1: berkeley-mike's server (mike_api.MikeAPI) and the evals it computed
        STOP_FILE = os.path.expanduser("~/Desktop/chess/run_logs/STOP_GAME")       # touch it to end the game at the next check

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

        def watch_service(b, want=None):
            """watch_move on the board-state service (run_logs/board_state/state.json: the overhead AND the side camera, fused per square,
            piece type and colour; 12-08, Jack). Fresh reads only (the service's read counter moves on); the same move must beat 'nothing
            moved' and every other move by SVC_MARGIN on 3 fresh reads in a row (want: that move only). -> the move, or None (stop file)."""
            sys.path.insert(0, os.path.expanduser("~/Desktop/chess/run_logs/board_state"))
            import board_state as BS
            path = Path(a.board_state)
            last_n, last, streak, t_said, t0 = None, None, 0, time.monotonic(), time.monotonic()
            t_inc = 0.0                          # when an incomplete read was last reported
            while True:
                if os.path.exists(STOP_FILE):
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
                if want is not None:
                    cw = next((c for c, m, _ in ranked if m == want.uci()), float("inf"))
                    other = min((c for c, m, _ in ranked if m != want.uci()), default=float("inf"))
                    # the arm's own move: known, so only 'it is on the board' is asked (a pale piece must not stall the game)
                    best, sure = want, still - cw >= 1.0 and other - cw >= 0.5
                    best_cost = cw
                    dest = chess.square_name(want.to_square)
                    other_mv = min((c for c, m, _ in ranked if m is not None and m != want.uci()), default=float("inf"))
                    if not sure and where.get(dest) is not None:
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
                if want is not None:             # 2026-12-10 (Nb7 took 43 s with the wrist's sighting at hand): each fresh read, for the log
                    say(f"  confirm read {last_n}: {want.uci()} {cw:.2f}, nothing moved {still:.2f}, best other move {other_mv:.2f}"
                        f"{'; the wrist saw it' if where.get(dest) is not None else ''}{'; sure' if sure else ''}")
                streak = (streak + 1) if (sure and best == last) else (1 if sure else 0)
                last = best if sure else None
                if streak >= 3:
                    return best
                if time.monotonic() - t_said > 75:
                    t_said = time.monotonic()
                    if want is not None:
                        speak(f"I am still waiting to see {spoken(GOAL.get('san', ''))} on the board.")
                    say(f"  watching (service) {round(time.monotonic() - t0)} s: best {best} {best_cost:.2f}, nothing moved {still:.2f}")

        SVC_MARGIN = float(os.environ.get("CL_SVC_MARGIN", "1.5"))      # 2026-12-10: one camera reading (side: no grid) gave d2d4 a 1.44 margin: the game waited forever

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
                res = {}

                def run():
                    try:
                        res["got"] = watch_service(b.copy(), want=mv)
                    except Exception as ex:  # noqa: BLE001
                        res["err"] = ex
                t = threading.Thread(target=run, name="early-confirm", daemon=True)
                t.start()
                EARLY.update(key=(b.fen(), mv.uci()), t=t, res=res, t0=time.monotonic())
                say(f"  confirming {b.san(mv)} with the board-state service from the release (the arm drives home meanwhile)")
            except Exception as ex:  # noqa: BLE001
                EARLY.clear()
                say(f"  early confirmation not started ({ex}); confirming after go-home")

        def auto_confirm(b, mv):
            """The arm's move, confirmed by the board-state service within 30 s; otherwise said out loud and watched until it is."""
            GOAL.update(board=b.copy(), mv=mv, san=b.san(mv))
            if a.cmd == "dry":                   # the twin's move never reaches the real board
                return ""
            if EARLY.get("key") == (b.fen(), mv.uci()):
                t, res, t0 = EARLY["t"], EARLY["res"], EARLY["t0"]
                EARLY.clear()
                t.join()
                if "err" not in res:
                    say(f"  {GOAL['san']} confirmed {time.monotonic() - t0:.1f} s after the release")
                    return "q" if res.get("got") is None else ""
                say(f"  the early confirmation failed ({res['err']}); confirming again")
            say(f"  confirming {GOAL['san']} with the board-state service")
            got = watch_service(b, want=mv)
            return "q" if got is None else ""

        def engine_game():
            from real.play import find_engine, open_engine
            eng, desc = open_engine(find_engine(None if a.engine == "stockfish" else a.engine), a.elo)
            human = chess.WHITE if a.human_white else chess.BLACK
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
            say(f"ENGINE: {desc}, {a.think:g} s a move. The person plays {'White' if human else 'Black'} on the board; the overhead "
                f"camera reads the moves, nobody types. Stop: touch {STOP_FILE}")
            fresh = board.board_fen() == chess.Board().board_fen()   # a relaunch from a game in progress goes on (2026-12-10: Mike heard "Let's play")
            speak(("Let's play" if fresh else "Back to the game") + f". You are {'white' if human else 'black'}. "
                  + ("Your move." if board.turn == human else ("I move first." if fresh else "My move.")))
            ply = len(board.move_stack)
            try:
                while not board.is_game_over() and ply < a.from_ply + a.max_plies:
                    if os.path.exists(STOP_FILE):
                        say("STOPPED: the stop file")
                        break
                    if board.turn == human:
                        t0 = time.monotonic()
                        say(f"YOUR MOVE ({'White' if human else 'Black'}, move {board.fullmove_number}): watching the board")
                        mike_status("waiting", "The player's turn: I'm watching the board for their move.")
                        mv = watch_move(board)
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
                        # 2026-12-10 (user: "please for any move that fails from now on. just auto retry after going back to home"):
                        # CL_MAX_TRIES tries (was 3), and a hop that stopped without raising comes up here too (RetryAbort)
                        tries = max(1, int(os.environ.get("CL_MAX_TRIES", "10")))
                        for k in range(tries):
                            try:
                                ans, took = arm_move(board, mv, san, row, prog, retry_follows=k < tries - 1)
                                break
                            except Exception as ex_try:  # noqa: BLE001
                                why_try = f"{type(ex_try).__name__}: {ex_try}"
                                if k == tries - 1 or "Abort" not in type(ex_try).__name__ or "E-STOP" in why_try or os.path.exists(STOP_FILE):
                                    raise                # an e-stop (or the stop file) is never retried (12-08: a Ctrl-C was taken as a stall)
                                held = prog.get("held")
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
                                row["tries"] = k + 2
                        row.update(done=True, seconds=round(time.monotonic() - t0, 1))
                        say(f"PLY {ply} {san}: {row.get('by')} in {row['seconds']} s (try {row.get('tries', 1)})" + (f"; {row['why']}" if row.get("why") else ""))
                        if ans == "q":
                            break
                        if row.get("by") != "hand" and a.board_state:
                            if auto_confirm(board, mv) == "q":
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
                                    break
                                for q in {p_.split(":")[0] for p_ in probs}:
                                    where.pop(q, None)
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
                if board.is_game_over():
                    o = board.outcome()
                    res = f"{board.result()} ({o.termination.name.lower().replace('_', ' ')})"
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
