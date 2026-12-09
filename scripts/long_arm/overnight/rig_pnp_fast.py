"""Unattended pick-and-place through the FAST mover (match/hands.py FastHands), each pick aimed at the overhead PiecePose reader's measured
piece position (2026-12-07 evening, #542). rig_pnp.py (Session.robot_move) aims every pick at the square's model point: first picks of pieces
Jack centred went 10 of 11, re-picks of pieces the arm itself placed 1 of 4 (they stand a few mm off and the blind grasp pushes them). This
runs the re-picks with the camera's position instead. Same unattended rules as rig_pnp.py:
  * a miss (Played.missed) with the board read unchanged: one retry with a fresh read, then skipped;
  * a stuck move: recover (FastHands.recover), read; the move done -> accepted, the board unchanged -> skipped, else STOP;
  * a confirmed servo reading >= --max-temp: rest and wait until <= --cool-to.

  scripts/long_arm/ik_py.sh .../rig_pnp_fast.py --config CFG --fen FEN --moves d6d8,... --execute [--record DIR] [--ignore sq,...]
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
from real.match.eyes import CameraEyes  # noqa: E402
from real.match.hands import FastHands  # noqa: E402
from real.match.referee import mismatches, say as say_mm, serious  # noqa: E402

ap = argparse.ArgumentParser()
common(ap)
ap.add_argument("--fen", required=True)
ap.add_argument("--moves", required=True)
ap.add_argument("--ignore", default="", help="squares the read check skips (model-only obstacles, pieces lying on the board)")
ap.add_argument("--max-temp", type=float, default=50.0)
ap.add_argument("--cool-to", type=float, default=42.0)
ap.add_argument("--cap", type=float, default=25.0)
a = ap.parse_args()
IGN = {q.strip() for q in a.ignore.split(",") if q.strip()}
s = build(a)
board = chess.Board(a.fen)
log = s.rec.dir if s.rec else Path("runs") / f"rig_pnp_fast_{time.strftime('%Y%m%d_%H%M%S')}"
log.mkdir(parents=True, exist_ok=True)
rows = []


def out(msg):
    print(msg, flush=True)


def bad(b, read):
    return [m for m in serious(mismatches(b, read)) if m.square not in IGN]


def temps():
    if not hasattr(s.driver, "read_telemetry"):
        return None
    for _ in range(10):                                            # Present_Temperature is refreshed every 10th telemetry call
        tel = s.driver.read_telemetry()
    return getattr(s.driver, "last_temp", None) or tel.get("temp")


def save():
    (log / "rig_pnp_fast.json").write_text(json.dumps(dict(fen0=a.fen, fen=board.fen(), rows=rows), indent=1, default=str) + "\n")


hands = FastHands(s, landing=None, wrist_look=False)
hands.cap_s = a.cap
eyes = CameraEyes.overhead(s, log / "reads")
stop = None
try:
    hands.rest(board)
    read = eyes.read()
    mm = bad(board, read)
    if mm:
        read = eyes.read(harder=True)
        mm = bad(board, read)
    if mm:
        stop = f"the board does not read as given: {say_mm(mm, 8)}"
    else:
        eyes.learn(board, read)
    for u in ([] if stop else [m.strip() for m in a.moves.split(",") if m.strip()]):
        mv = chess.Move.from_uci(u)
        pc = board.piece_at(mv.from_square)
        if pc is None or (board.piece_at(mv.to_square) is not None and board.piece_at(mv.to_square).color == pc.color):
            out(f"MOVE {u}: SKIPPED (no piece on {u[:2]} or own piece on {u[2:]})")
            rows.append(dict(move=u, result="skipped"))
            continue
        board.turn = pc.color
        after = board.copy()
        after.push(mv)
        for tries in (1, 2):
            t0 = time.monotonic()
            played = hands.play(board, mv, read, ())
            row = dict(move=u, piece=pc.symbol(), try_=tries, done=played.done, missed=played.missed, stuck=played.stuck, why=played.why,
                       plan_s=round(played.plan_s, 2), motion_s=round(played.motion_s, 2), seconds=round(time.monotonic() - t0, 1))
            if played.stuck:
                lost = hands.recover(board, mv)
                row["recover"] = lost or "at rest"
                if lost:
                    rows.append(row)
                    stop = f"stuck on {u} and no way back to rest: {lost[:300]}"
                    break
            read = eyes.read()
            pb, pa = bad(board, read), bad(after, read)
            row.update(read_before=say_mm(pb, 6) if pb else "", read_after=say_mm(pa, 6) if pa else "")
            if played.done and pa:
                read = eyes.read(harder=True)
                pa = bad(after, read)
            if not pa:
                row["result"] = "done" if played.done else "not done by the plan, but the board reads it done"
                rows.append(row)
                board = after
                eyes.learn(board, read)
                out(f"MOVE {u} ({pc.symbol()}): {row['result']} in {row['seconds']} s (plan {row['plan_s']} s, motion {row['motion_s']} s), try {tries}")
                break
            if not pb:
                row["result"] = "missed, board unchanged" + (": retry" if tries == 1 else ": skipped")
                rows.append(row)
                out(f"MOVE {u} ({pc.symbol()}): {row['result']} ({played.why})")
                if tries == 1:
                    continue
                break
            row["result"] = "board reads neither before nor after"
            rows.append(row)
            stop = f"after {u} the board reads neither: before {say_mm(pb, 4)} / after {say_mm(pa, 4)}"
            break
        save()
        if stop:
            break
        t = temps()
        if t and max(t) >= a.max_temp and (temps() or [0]) and max(temps() or [0]) >= a.max_temp:
            out(f"  HOT {t}: resting until every servo is <= {a.cool_to:.0f} C")
            hands.rest(board)
            t_hot = time.monotonic()
            while True:
                time.sleep(60)
                t = temps()
                out(f"  cooling {round((time.monotonic() - t_hot) / 60)} min: {t}")
                if t and max(t) <= a.cool_to:
                    break
                if time.monotonic() - t_hot > 30 * 60:
                    stop = f"did not cool in 30 min: {t}"
                    break
            if stop:
                break
    if stop:
        out(f"STOP: {stop}")
    done = [r for r in rows if r.get("result", "").startswith(("done", "not done by the plan"))]
    out(f"PNP-FAST: {len(done)} moves done of {len({r['move'] for r in rows})} tried; final {board.fen()}")
finally:
    save()
    try:
        hands.rest(board)
    except Exception as ex:  # noqa: BLE001
        out(f"rest at the end failed: {ex}")
    s.close()
