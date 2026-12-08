"""Play a recorded game on the real arm, move by move, with Session.robot_move: the twin's Motion planner, the path the 12-07 rank-1
fixes (hold trim keep-close, pre-close settle, setup.surface) were checked on. selfplay.py's fast mover plans without segment kinds, so
none of those run there (12-07: blind misses at d5 and g1, the elbow 4.1 deg behind at the close).
Every failed or unverified move pauses: the person puts it right and answers on stdin (a FIFO when run unattended).

  scripts/long_arm/ik_py.sh .../play_game.py --config calib/ik_real_long.json --game "WorldChamp1963#22" [--from-ply N] --execute < FIFO
"""
import argparse
import json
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


def read_check(expect):
    """The overhead read against the expected position -> list of problems ([] = matches)."""
    from real.board_reader import make_reader
    from real.preflight_checks import describe_read
    cam = s.rig.get("overhead")
    if cam is None:
        return []
    reader = make_reader(s.cfg, cam, None)
    seen = reader.more(reader.read())
    reader.calibrate(expect, seen)
    problems, _ = describe_read(expect, seen, reader)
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
                rep = s.robot_move(board, mv)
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
