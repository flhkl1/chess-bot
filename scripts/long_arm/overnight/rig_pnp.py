"""Unattended pick-and-place on the real board (2026-12-07 evening, #542; Jack away, "whichever pieces you see standing, try to execute
successful moves"). A list of moves from a known position, each through Session.robot_move: the twin's Motion planner, the replayer's grasp
corrections (hold trim keep-close, pre-close settle) and the camera check of the result.

Unattended rules (no person to put the board right):
  * a miss ("closed on nothing") with the board read unchanged: one retry, then the move is skipped (the board is as before);
  * an abort after which the board reads as the move done (2026-12-07: c2c4 placed, then a #538 stall on the way home): accepted;
  * a plan the planner refuses: skipped (nothing moved);
  * anything else (the board reads neither before nor after, a piece left in the jaw, a servo at 50 C or more): park and STOP.

  scripts/long_arm/ik_py.sh .../rig_pnp.py --config CFG --fen FEN --moves e7e5,e5e7,... --execute [--record DIR]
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
ap.add_argument("--fen", required=True, help="the board as it stands (fallen pieces: model them as pawns, the planner then keeps off them)")
ap.add_argument("--moves", required=True, help="comma-separated UCI moves, any colour, legality not required")
ap.add_argument("--max-temp", type=float, default=50.0)
ap.add_argument("--ignore", default="", help="squares the read check skips: obstacles modelled in the FEN that are not there (12-07: a placeholder on g4 for a knight standing between f4 and g4)")
ap.add_argument("--cool-to", type=float, default=42.0, help="after a hot stop, wait parked until every servo is at or under this (C)")
a = ap.parse_args()
s = build(a)
board = chess.Board(a.fen)
log = s.rec.dir if s.rec else Path("runs") / f"rig_pnp_{time.strftime('%Y%m%d_%H%M%S')}"
log.mkdir(parents=True, exist_ok=True)
rows = []


def say(msg):
    print(msg, flush=True)


def read_problems(expect):
    """The overhead read against `expect` -> list of problems ([] = matches); None without a camera."""
    from real.board_reader import make_reader
    from real.preflight_checks import describe_read
    cam = s.rig.get("overhead")
    if cam is None:
        return None
    reader = make_reader(s.cfg, cam, None)
    seen = reader.more(reader.read())
    reader.calibrate(expect, seen)
    problems, _ = describe_read(expect, seen, reader)
    skip = tuple(f"{q.strip()}:" for q in a.ignore.split(",") if q.strip())
    return [p for p in problems if not p.startswith(skip)] if skip else problems


def park(b):
    """Home from wherever the arm stopped: first with the board as believed minus the moving piece (the twin may hold it where the jaw is),
    then the empty-board park (lifts straight up first)."""
    for bb in (b, chess.Board(None)):
        try:
            s.snap_home(bb)
            return True
        except Exception as ex:  # noqa: BLE001
            say(f"  park with {'the board' if bb is b else 'an empty board'} failed: {type(ex).__name__}: {ex}")
    return False


def _temps():
    if not hasattr(s.driver, "read_telemetry"):
        return None
    for _ in range(10):                                            # the driver reads Present_Temperature every 10th call (last_temp)
        tel = s.driver.read_telemetry()
    return getattr(s.driver, "last_temp", None) or tel.get("temp") or tel.get("temperature")


def too_hot():
    """A fresh reading at max_temp or more, confirmed by a second fresh reading (12-07 18:16: one gripper sample read 56 C and 35 C a minute
    later, a single-sample glitch; 12-07 19:05: 'two checks in a row' one move apart let the elbow reach 60 C)."""
    t = _temps()
    if not t or max(t) < a.max_temp:
        return False, t
    t2 = _temps()
    return bool(t2) and max(t2) >= a.max_temp, t2


def save():
    (log / "rig_pnp.json").write_text(json.dumps(dict(fen0=a.fen, fen=board.fen(), rows=rows), indent=1) + "\n")


stop = None
try:
    for u in [m.strip() for m in a.moves.split(",") if m.strip()]:
        mv = chess.Move.from_uci(u)
        pc = board.piece_at(mv.from_square)
        if pc is None:
            say(f"MOVE {u}: SKIPPED, no piece on {u[:2]} in the believed board")
            rows.append(dict(move=u, result="skipped: no piece"))
            continue
        if board.piece_at(mv.to_square) is not None and board.piece_at(mv.to_square).color == pc.color:
            say(f"MOVE {u}: SKIPPED, own piece on {u[2:]}")
            rows.append(dict(move=u, result="skipped: own piece on target"))
            continue
        board.turn = pc.color
        after = board.copy()
        after.push(mv)
        for tries in (1, 2):
            t0 = time.monotonic()
            row = dict(move=u, piece=pc.symbol(), try_=tries, capture=board.is_capture(mv))
            try:
                rep = s.robot_move(board, mv)
                row.update(result="done", verified=rep.verified, note=rep.note, seconds=round(time.monotonic() - t0, 1))
                if rep.verified is False:
                    pr = read_problems(after)
                    row["read_after"] = pr
                    if pr:
                        row["result"] = "done, board off"
                        stop = f"after {u} the board reads off: {pr[:6]}"
                say(f"MOVE {u} ({pc.symbol()}): {row['result']} in {row['seconds']} s, try {tries}; verified {rep.verified} {rep.note}")
                rows.append(row)
                if row["result"] == "done":
                    board = after
                break
            except Exception as ex:  # noqa: BLE001
                why = f"{type(ex).__name__}: {ex}"
                row.update(seconds=round(time.monotonic() - t0, 1), why=why)
                say(f"MOVE {u} ({pc.symbol()}): FAILED try {tries}: {why}")
                if "Abort" not in type(ex).__name__:                 # a refused plan: nothing moved
                    row["result"] = "refused (nothing moved)"
                    rows.append(row)
                    break
                parked = park(board.copy())
                pb, pa = read_problems(board), read_problems(after)
                row.update(parked=parked, read_before=pb, read_after=pa)
                if not parked:
                    row["result"] = "aborted, could not park"
                    rows.append(row)
                    stop = "could not park after an abort"
                    break
                if pa == []:
                    row["result"] = "aborted after the move was done (board reads the move done)"
                    rows.append(row)
                    board = after
                    break
                if pb == [] and "closed on nothing" in why and tries == 1:
                    row["result"] = "missed, board unchanged: retry"
                    rows.append(row)
                    continue
                if pb == []:
                    row["result"] = "aborted, board unchanged: skipped"
                    rows.append(row)
                    break
                row["result"] = "aborted, board reads neither before nor after"
                rows.append(row)
                stop = f"after the abort on {u} the board reads neither before nor after: before {pb[:4]} / after {pa[:4]}"
                break
        save()
        hot, temps = too_hot()
        if hot and not stop:
            # 12-07: the elbow climbs ~2-3 C per grasp at long reach (35 -> 49 C in five moves) and cools ~1 C/min parked: park and wait
            say(f"  HOT {temps}: parking until every servo is <= {a.cool_to:.0f} C")
            park(board)
            t_hot = time.monotonic()
            while True:
                time.sleep(60)
                for _ in range(10):                                    # Present_Temperature is refreshed every 10th telemetry call
                    s.driver.read_telemetry()
                t_now = getattr(s.driver, "last_temp", None)
                say(f"  cooling {round((time.monotonic() - t_hot) / 60)} min: {t_now}")
                if t_now and max(t_now) <= a.cool_to:
                    break
                if time.monotonic() - t_hot > 30 * 60:
                    stop = f"did not cool below {a.cool_to} C in 30 min: {t_now}"
                    break
        if stop:
            say(f"STOP: {stop}")
            break
    ok = sum(1 for r in rows if r.get("result", "").startswith(("done", "aborted after")))
    say(f"PNP: {ok} moves done of {len({r['move'] for r in rows})} tried; {sum(1 for r in rows if r.get('result') == 'missed, board unchanged: retry')} retries; final {board.fen()}")
finally:
    save()
    try:
        s.go_home(board)
    except Exception as ex:  # noqa: BLE001
        say(f"go home at the end failed: {ex}")
        park(board)
    s.close()
