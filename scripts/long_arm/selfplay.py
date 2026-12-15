"""The robot plays BOTH sides of a recorded game on the real board (2026-12-05, Jack: "play a full chess game ... < 10 s per move").

Every ply is one FastHands move (match/hands.py: the fast mover, the landing aim of the pawn tour, a wrist look at the first pick). The
overhead PiecePose reader reads the board before each move (where the pieces stand: the pick and the twin's clearance) and checks it
after. Captures of either side go to the robot's tray, in order (the twin parks them there). A ply the arm cannot make stops the game:
the state is saved, and `--from-ply` goes on after the human has put the board right.

    scripts/long_arm/ik_py.sh scripts/long_arm/selfplay.py --config calib/ik_real_long.json --game WorldChamp2012#8 [--execute] < FIFO
    (Enter on the FIFO answers a pause: the board was put right)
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
from real.match.eyes import CameraEyes, TrustingEyes  # noqa: E402
from real.match.hands import FastHands  # noqa: E402
from real.match.landing import Landing, landing_path  # noqa: E402
from real.match.referee import Referee, mismatches, say, serious  # noqa: E402
from real.match.run import recorded  # noqa: E402

ap = argparse.ArgumentParser()
common(ap)
ap.add_argument("--game", required=True, help="index or id in ik_chess/games/world_championships.jsonl")
ap.add_argument("--from-ply", type=int, default=0)
ap.add_argument("--max-plies", type=int, default=400)
ap.add_argument("--cap", type=float, default=25.0, help="refuse a plan longer than this (s); moves over 10 s are flagged")
ap.add_argument("--no-check", action="store_true", help="no board read after a move (dry runs read nothing anyway)")
ap.add_argument("--no-look", action="store_true", help="the wrist aim off (open loop): 12-07, its look bias predates the flat_top hand-eye refit")
a = ap.parse_args()


def victim(board, mv):
    if not board.is_capture(mv):
        return None
    sq = mv.to_square if not board.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
    p = board.piece_at(sq)
    return p.color == chess.WHITE, p.symbol().upper()


def pause(text):
    print(f"PAUSE: {text} Enter when done.", flush=True)
    sys.stdin.readline()


g = recorded(a.game)
s = build(a)
try:
    log = s.rec.dir if s.rec else Path("runs") / f"selfplay_{time.strftime('%Y%m%d_%H%M%S')}"
    log.mkdir(parents=True, exist_ok=True)
    landing = Landing.load(landing_path(s.cfg), s.twin.L)
    print(f"selfplay: {g['id']} {g['white']} - {g['black']} {g['result']}, {len(g['uci'])} plies; aim: "
          f"{'landing map ' + landing_path(s.cfg) if landing else 'none'}", flush=True)
    hands = FastHands(s, landing=landing, wrist_look=not a.no_look)
    hands.cap_s = a.cap
    board, tray = chess.Board(), []
    for u in g["uci"][:a.from_ply]:
        mv = chess.Move.from_uci(u)
        v = victim(board, mv)
        if v:
            tray.append(v)
        board.push(mv)
    eyes = CameraEyes.overhead(s, log / "reads") if s.rig.get("overhead") is not None else TrustingEyes(Referee(chess.BLACK, board))
    hands.rest(board)
    read = eyes.read()
    while not a.no_check and serious(mismatches(board, read)):
        pause(f"the board does not show the position before ply {a.from_ply} ({say(serious(mismatches(board, read)), 10)}): put it right.")
        read = eyes.read(harder=True)
    eyes.learn(board, read)
    rows = []
    end = min(len(g["uci"]), a.from_ply + a.max_plies)
    for ply in range(a.from_ply, end):
        mv = chess.Move.from_uci(g["uci"][ply])
        san = board.san(mv)
        if mv.promotion:
            pause(f"ply {ply} {san} is a promotion: make it by hand.")
            board.push(mv)
            read = eyes.read()
            continue
        t0 = time.monotonic()
        played = hands.play(board, mv, read, tuple(tray))
        tries = 1
        if played.missed:
            tries = 2
            first = played
            played = hands.play(board, mv, eyes.read(), tuple(tray))
            played.plan_s += first.plan_s
            played.motion_s += first.motion_s
        move_s = time.monotonic() - t0
        row = dict(ply=ply, san=san, uci=mv.uci(), done=played.done, tries=tries, move_s=round(move_s, 2), plan_s=round(played.plan_s, 2),
                   motion_s=round(played.motion_s, 2), why=played.why)
        if not played.done:
            rows.append(row)
            s.event("selfplay_ply", **row)
            print(f"PLY {ply} {san}: FAILED ({played.why})", flush=True)
            if played.stuck:
                pause("the arm stopped mid-move: take any piece out of the gripper, hands clear (the arm then goes back to rest).")
                lost = hands.recover(board, mv)
                if lost:                    # 12-07, 2. c4: no way back used to kill the game; the arm holds where it is: report, wait, retry once
                    s.event("selfplay_recover", ply=ply, ok=False, why=lost[:2000])
                    print(f"PLY {ply} {san}: the arm could not go back to rest ({lost[:300]})", flush=True)
                    pause("the arm holds where it stopped: clear its way (it then tries once more).")
                    lost = hands.recover(board, mv)
                    if lost:
                        s.event("selfplay_recover", ply=ply, ok=False, why=lost[:2000])
                        print(f"PLY {ply} {san}: still not at rest ({lost[:300]}): the next move starts from there", flush=True)
            pause(f"make {san} ({mv.uci()}) by hand.")
        v = victim(board, mv)
        if v:
            tray.append(v)
        board.push(mv)
        t1 = time.monotonic()
        read = eyes.read() if not a.no_check else read
        row["read_s"] = round(time.monotonic() - t1, 2)
        mm = [] if a.no_check else serious(mismatches(board, read))
        if mm:
            read = eyes.read(harder=True)
            mm = serious(mismatches(board, read))
        row["board_ok"] = not mm
        if played.done:
            rows.append(row)
            s.event("selfplay_ply", **row)
        print(f"PLY {ply} {san}: {'OK' if played.done else 'by hand'} in {move_s:.1f} s (plan {played.plan_s:.1f}, motion {played.motion_s:.1f}, "
              f"tries {tries}); read {row['read_s']:.1f} s; board {'OK' if not mm else 'OFF: ' + say(mm, 6)}", flush=True)
        (log / "selfplay.json").write_text(json.dumps(dict(game=g["id"], next_ply=ply + 1, fen=board.fen(), tray=tray, plies=rows), indent=1) + "\n")
        if mm:
            pause(f"after ply {ply} {san} the board reads off ({say(mm, 10)}): put it right.")
            read = eyes.read(harder=True)
        else:
            eyes.learn(board, read)
    done = [r for r in rows if r["done"]]
    if done:
        t = np.array([r["move_s"] for r in done])
        print(f"SELFPLAY: {len(done)} of {len(rows)} plies by the arm, {sum(r['tries'] == 1 for r in done)} first try; move median {np.median(t):.1f} s, "
              f"max {t.max():.1f} s, over 10 s: {int((t > 10).sum())}; board checks off: {sum(not r.get('board_ok', True) for r in rows)}", flush=True)
finally:
    s.close()
