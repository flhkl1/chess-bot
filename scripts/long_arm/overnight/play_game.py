"""Play a recorded game on the real arm, move by move, with Session.robot_move (the twin's Motion planner; --fast: Session.move_fast_first, #598: the fast mover first at the rig's 2.5 s
search budget, then robot_move), the path the 12-07 rank-1
fixes (hold trim keep-close, pre-close settle, setup.surface) were checked on. selfplay.py's fast mover plans without segment kinds, so
none of those run there (12-07: blind misses at d5 and g1, the elbow 4.1 deg behind at the close).
Every failed or unverified move pauses: the person puts it right and answers on stdin (a FIFO when run unattended).

  scripts/long_arm/ik_py.sh .../play_game.py --config calib/ik_real_long.json --game "WorldChamp1963#22" [--from-ply N] --execute < FIFO
"""
import argparse
import json
import select
import sys
import time
from pathlib import Path

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401

import chess  # noqa: E402

from real.cli import build, common  # noqa: E402

ap = argparse.ArgumentParser()
common(ap)
ap.add_argument("--game", required=True, help="id in ik_chess/games/world_championships.jsonl")
ap.add_argument("--from-ply", type=int, default=0)
ap.add_argument("--max-plies", type=int, default=400)
ap.add_argument("--human-white", action="store_true", help="the person plays White by hand; the arm plays Black only (12-07, Jack)")
ap.add_argument("--watch", action="store_true", help="with --human-white: no Enter for White's moves; the overhead camera watches until the board reads the move made (two reads in a row), then the arm replies (12-08, Jack: play normally)")
ap.add_argument("--ignore", default="", help="squares the read check skips (12-08: the far queenside corner a1-c2, where the overhead reader assigns the small far pieces to the wrong squares)")
ap.add_argument("--fast", action="store_true", help="try the fast mover first (Session.move_fast_first, #598) and fall back to the slow physics planner; default OFF until #597 passes on the arm (e7e5 + the 6-pawn tour) and the executed-path clearance check is clear")
ap.add_argument("--fast-budget", type=float, default=2.5, help="s of grasp search the fast mover gets per pick-and-place before the slow planner takes over")
ap.add_argument("--ignore-colour", action="store_true", help="the read check ignores colour-only disagreements (12-08: a white pawn on g3 read black in the afternoon light); occupancy still counts")
a = ap.parse_args()
g = next(x for x in map(json.loads, open("ik_chess/games/world_championships.jsonl")) if x["id"] == a.game)
moves = g.get("moves") or g.get("uci")
moves = moves.split() if isinstance(moves, str) else list(moves)
s = build(a)
board = chess.Board()
for u in moves[:a.from_ply]:
    board.push_uci(u)
print(f"game {a.game} {g.get('white')} - {g.get('black')}, {len(moves)} plies; from ply {a.from_ply}: {board.fen()}", flush=True)
rows = []
log = s.rec.dir if s.rec else Path("runs") / f"play_game_{time.strftime('%Y%m%d_%H%M%S')}"
log.mkdir(parents=True, exist_ok=True)


READER = []


def read_check(expect):
    """The overhead read against the expected position -> list of problems ([] = matches)."""
    from real.board_reader import make_reader
    from real.preflight_checks import describe_read
    cam = s.rig.get("overhead")
    if cam is None:
        return []
    if not READER:
        READER.append(make_reader(s.cfg, cam, None))
    reader = READER[0]
    seen = reader.more(reader.read())
    reader.calibrate(expect, seen)
    problems, _ = describe_read(expect, seen, reader)
    if a.ignore_colour:
        problems = [p for p in problems if "looks" not in p]
    skip = tuple(f"{q.strip()}:" for q in a.ignore.split(",") if q.strip())
    if skip:
        problems = [p for p in problems if not p.startswith(skip)]
    return problems


def pause(msg, choices="Enter when done"):
    """-> the answer line: '' = done by hand / put right, 'r' = retry the move with the arm, 'q' = stop the game (unattended runs)."""
    print(f"PAUSE: {msg} {choices}.", flush=True)
    return sys.stdin.readline().strip().lower()


try:
    stop = False
    for ply in range(a.from_ply, min(len(moves), a.from_ply + a.max_plies)):
        mv = chess.Move.from_uci(moves[ply])
        san = board.san(mv)
        if a.human_white and board.turn == chess.WHITE and a.watch:
            after = board.copy()
            after.push(mv)
            print(f"YOUR MOVE (White): {san} ({mv.uci()}); watching the board", flush=True)
            seen_ok, t_w, t_said, told = 0, time.monotonic(), 0.0, None
            moved = {chess.square_name(q) for q in chess.SQUARES if board.piece_at(q) != after.piece_at(q)}     # the squares the move changes (castling: all four)
            while seen_ok < 2:
                # 12-08: only the moved squares count. The reader places the tall wooden king/queen (73/81 mm) one rank too far from the
                # camera (d3 read as d2, e8 as e7), so a whole-board match never came while Jack had castled long since.
                probs = [p for p in read_check(after) if p.split(":")[0] in moved]
                seen_ok = seen_ok + 1 if not probs else 0
                if probs and time.monotonic() - t_said > 30:
                    t_said = time.monotonic()
                    print(f"  waiting {round(t_said - t_w)} s: {'; '.join(probs[:3])}", flush=True)
                # 12-08 16:48: in the evening light the reader missed 9 white pieces and placed others a rank off (25 seen, 15 off), so the
                # person's word also counts: a line on stdin ('' = made, q = stop) ends the watch
                if select.select([sys.stdin], [], [], 1.5)[0]:
                    told = sys.stdin.readline().strip().lower()
                    break
            if told == "q":
                print(f"STOPPED before pushing ply {ply} {san}", flush=True)
                break
            print(f"PLY {ply} {san}: {'confirmed by the person' if told is not None else 'seen on the board'} after {round(time.monotonic() - t_w)} s", flush=True)
            rows.append(dict(ply=ply, san=san, uci=mv.uci(), by="human", seen_s=round(time.monotonic() - t_w, 1), confirmed=told is not None))
            board.push(mv)
            continue
        if a.human_white and board.turn == chess.WHITE:
            while True:
                ans = pause(f"your move (White): make {san} ({mv.uci()}) on the board, hands clear.", "Enter when made, q = stop")
                if ans == "q":
                    break
                after = board.copy()
                after.push(mv)
                probs = read_check(after)
                if not probs:
                    print(f"PLY {ply} {san}: made by hand; the board reads right", flush=True)
                    break
                print(f"PLY {ply} {san}: the board does not read as expected: {'; '.join(probs[:6])}", flush=True)
            rows.append(dict(ply=ply, san=san, uci=mv.uci(), by="human"))
            if ans == "q":
                print(f"STOPPED before pushing ply {ply} {san}", flush=True)
                break
            board.push(mv)
            continue
        tries = 0
        while True:
            tries += 1
            t0 = time.monotonic()
            row = dict(ply=ply, san=san, uci=mv.uci(), tries=tries)
            try:
                rep = s.move_fast_first(board, mv, budget_s=a.fast_budget) if a.fast else s.robot_move(board, mv)
                row.update(done=True, verified=rep.verified, note=rep.note, seconds=round(time.monotonic() - t0, 1))
                print(f"PLY {ply} {san}: DONE in {row['seconds']} s (try {tries}); verified {rep.verified} {rep.note}", flush=True)
                ans = ""
                if rep.verified is False:
                    ans = pause(f"after ply {ply} {san} the camera check disagrees ({rep.note}): put the board right.", "Enter when right, q = stop")
            except Exception as ex:  # noqa: BLE001  (abort, refused plan: the person makes the move, or the arm retries)
                row.update(done=False, why=f"{type(ex).__name__}: {ex}", seconds=round(time.monotonic() - t0, 1))
                print(f"PLY {ply} {san}: FAILED (try {tries}): {row['why']}", flush=True)
                ans = pause(f"take any piece out of the gripper, then make {san} ({mv.uci()}) by hand; hands clear (the arm then goes home).",
                            "Enter = made by hand, r = retry with the arm, q = stop")
            rows.append(row)
            (log / "play_game.json").write_text(json.dumps(dict(game=a.game, rows=rows, fen=board.fen()), indent=1) + "\n")
            if ans == "r":
                continue
            stop = ans == "q"
            break
        if stop:
            print(f"STOPPED before pushing ply {ply} {san} (the board is as before it)", flush=True)
            break
        board.push(mv)
    arm = [r for r in rows if r.get("by") != "human"]
    print(f"GAME: {sum(r.get('done', False) for r in arm)} of {len(arm)} arm moves done, {len(rows) - len(arm)} by hand; final {board.fen()}", flush=True)
finally:
    try:
        s.go_home(board)
    except Exception as ex:  # noqa: BLE001
        print(f"go home failed: {ex}", flush=True)
    s.close()
