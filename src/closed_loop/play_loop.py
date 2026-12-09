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
        p.add_argument("--max-temp", type=float, default=50.0, help="a servo at this or more (two readings): the arm parks and waits")
        p.add_argument("--cool-to", type=float, default=42.0)
    a = ap.parse_args()
    if a.cmd == "play" and not (a.execute and a.i_am_at_the_robot):
        sys.exit("play moves the real arm: add --execute --i-am-at-the-robot (and be there, hand on the power switch)")
    if a.cmd == "dry" and (a.execute or a.hover):
        sys.exit("dry never touches the hardware")
    if a.ideal and a.cmd != "dry":
        sys.exit("--ideal is for dry")
    if (a.game is None) == (a.moves is None):
        sys.exit("give --game ID or --moves (with --fen)")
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
    else:
        moves = [m.strip() for m in a.moves.split(",") if m.strip()]
        board = chess.Board(a.fen) if a.fen else chess.Board()
        title = f"moves {a.moves}"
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
                auto = a.open_loop == "auto"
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

        def give_up_piece(what):
            """The loop stopped with the piece in the jaw, lifted over the board."""
            pause(f"the arm holds the {what} over the board. Take hold of the piece: Enter opens the jaw (it then goes home).", "Enter = open the jaw")
            if a.cmd == "play":
                w.jaw_here(a.open_deg)

        def arm_move(b, mv, san, row):
            """One move of the arm's. -> (answer: '' go on, 'r' retry, 'q' stop; the piece taken, if the arm put one on the table)."""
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
            hops, done_hops, why = hops_of(b, mv), 0, None
            bad = not_for_loop(hops)
            use_loop = not bad
            if bad:
                why = f"{', '.join(bad)} not for the loop (--open-loop {a.open_loop})"
            row["hops"] = []
            for i, (bb, x, y) in enumerate(hops if use_loop else []):
                pc = bb.piece_at(chess.parse_square(x))
                typ = chess.piece_name(pc.piece_type)
                t0 = time.monotonic()
                res = RR.hop(a, R, bb, x, y, P=P[typ], prior=where.get(x), from_here=i > 0, live=a.cmd == "play", crowd=True,
                             drop=None if y is not None else (lambda bb=bb, x=x: table_slot(bb, x)),
                             z_tall=tallest(bb, but=(x,)), log_name=f"loop_log_{row['ply']:03d}_{x}{y or 'x'}.json")
                h = dict(piece=pc.symbol(), frm=x, to=y or "table", ok=res["ok"], stage=res["stage"], why=res["why"], seconds=round(time.monotonic() - t0, 1),
                         jaw_deg=res.get("jaw_deg"), seen_err_mm=(res["post"] or {}).get("seen_err_mm"))
                row["hops"].append(h)
                say(f"  hop {x} -> {y or 'table'} ({pc.symbol()}): {'done' if res['ok'] else 'STOPPED at ' + res['stage'] + ': ' + str(res['why'])} in {h['seconds']} s"
                    + (f"; seen {h['seen_err_mm']} mm from the centre" if h["seen_err_mm"] is not None else ""))
                where.pop(x, None)
                if res["ok"] or res["stage"] == "released":
                    done_hops += 1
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
                            res = RR.hop(a, R, badj, y, y, P=P[typ], prior=np.asarray(post["seen_xy"], float), from_here=False,
                                         live=a.cmd == "play", crowd=True, z_tall=tallest(badj, but=(y,)), place_shift=shift,
                                         log_name=f"loop_log_{row['ply']:03d}_{y}{y}_adj{k + 1}.json")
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
                    row.update(by="hand", why=why)
                    give_up_piece(f"{typ} of {x}")
                    s.go_home(b)
                    return pause(f"the loop stopped with the piece in the jaw ({why}). Make {san} ({mv.uci()}) by hand"
                                 + (" (a piece the arm has put on the table stays there)" if done_hops and victim is not None else "")
                                 + ", or put every piece back as before the move; hands clear.",
                                 "Enter = made by hand, r = retry with the arm (pieces put back), q = stop"), None
                break
            if use_loop and done_hops == len(hops):
                s.go_home(after)
                row.update(by="loop")
                return "", victim
            # the runner's open-loop planner makes the move, or what is left of it (after a taken piece is on the table: the mover's
            # move alone; after the king's hop of a castle: the rook's)
            if a.no_fallback and use_loop:
                row.update(by="hand", why=why)
                s.go_home(b)
                return pause(f"the loop stopped before the grasp ({why}). Make {san} ({mv.uci()}) by hand; hands clear.",
                             "Enter = made by hand, r = retry with the arm, q = stop"), None
            bb, x, y = hops[done_hops] if use_loop else (b, None, None)
            rest = mv if (not use_loop or done_hops == 0) else chess.Move.from_uci(x + y)
            say(f"  the runner's open-loop planner makes {rest.uci()} ({why})")
            try:
                rep = s.robot_move(bb if rest is not mv else b, rest)
            except Exception as ex:  # noqa: BLE001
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
