"""The board state, continuously, from the overhead and the side camera (2026-12-08, Jack: "the board state should be running continuously
asynchronously. rather than asking for the board state, there should be a process automatically updating it").

Every ~2.5 s: the newest full-size frames the cameras' owner wrote (run_logs/live/<cam>_full.jpg: the robot program's own cameras during a
run, the panel's idle grabs otherwise; touching run_logs/live/REQUEST keeps the idle grabs going) -> board_state.read_board (both
cameras, fused per square, piece type and colour) -> the position: the tracked FEN advances only when one legal move fits clearly better
than the position as it stands AND than every other move, on 3 fresh reads in a row (a hand or the arm over the board never fits a move).
Everything goes to run_logs/board_state/state.json (written atomically): the fused read, each camera's read, the tracked FEN, the last
moves seen, the frames' ages. Programs read that file; nothing else opens a camera for the board.

  python board_state_service.py --fen FEN       (the position on the board when it starts)
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import board_state as BS  # noqa: E402

LIVE = Path.home() / "Desktop/chess/run_logs/live"
OUT = Path.home() / "Desktop/chess/run_logs/board_state/state.json"
CAMS = {"overhead": "overhead", "side": "diagonal"}      # the board reader's name -> the live file's name
MARGIN, STREAK, MAX_AGE = float(os.environ.get("BS_MARGIN", "1.5")), 3, 8.0   # 2026-12-10: BS_MARGIN=1.0 while only the overhead reads the board


def frames():
    """-> ({cam: image}, {cam: age s}) from the live files no older than MAX_AGE."""
    out, ages = {}, {}
    now = time.time()
    for cam, name in CAMS.items():
        f, j = LIVE / f"{name}_full.jpg", LIVE / f"{name}.json"
        try:
            t = json.loads(j.read_text()).get("t") or json.loads(j.read_text()).get("time") or f.stat().st_mtime
        except Exception:  # noqa: BLE001
            t = f.stat().st_mtime if f.exists() else 0
        t = float(t) if not isinstance(t, str) else f.stat().st_mtime
        ages[cam] = round(now - t, 1)
        if f.exists() and now - t <= MAX_AGE:
            img = cv2.imread(str(f))
            if img is not None:
                out[cam] = img
    return out, ages


def write(state):
    tmp = OUT.with_suffix(".tmp")
    tmp.write_text(json.dumps(state, indent=1, default=str))
    os.replace(tmp, OUT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fen", required=True)
    ap.add_argument("--weights", default=str(Path.home() / "Desktop/chess/yuan-closed-loop/weights/pose_v2_set42.pt"))
    ap.add_argument("--period", type=float, default=2.5)
    a = ap.parse_args()
    from ultralytics import YOLO
    model = YOLO(a.weights)
    import chess
    fen, naming, moves = a.fen, {}, []
    try:                                 # 12-08: a restart keeps the moves seen so far (the panel's move list) when it resumes that position
        prev = json.loads(OUT.read_text())
        if prev.get("fen", "").split(" ")[:4] == fen.split(" ")[:4]:
            moves = list(prev.get("moves") or [])
    except Exception:  # noqa: BLE001
        pass
    cand, streak, n = None, 0, 0
    last_req = 0.0
    while True:
        t0 = time.time()
        if t0 - last_req > 20:
            (LIVE / "REQUEST").touch()
            last_req = t0
        imgs, ages = frames()
        state = dict(t=round(t0, 2), fen=fen, moves=moves[-20:], ages=ages, ok=False)
        if not imgs:
            state["why"] = "no fresh frames"
            write(state)
            time.sleep(a.period)
            continue
        r = BS.read_board(imgs, model, fen, naming)
        naming = r["naming"]
        ranked = BS.rank_positions(r["fused"], fen)
        still = next(c for c, m, _ in ranked if m is None)
        best = ranked[0]
        second = next((c for c, m, _ in ranked if m is not None and m != best[1]), float("inf")) if best[1] else None
        move_now = None
        if best[1] is not None and still - best[0] >= MARGIN and (second is None or second - best[0] >= MARGIN):
            move_now = best[1]
        streak = streak + 1 if (move_now and move_now == cand) else (1 if move_now else 0)
        cand = move_now
        if streak >= STREAK:
            b = chess.Board(fen)
            mv = chess.Move.from_uci(move_now)
            moves.append(dict(uci=move_now, san=b.san(mv), t=round(t0, 1)))
            b.push(mv)
            fen = b.fen()
            cand, streak = None, 0
            print(f"{time.strftime('%T')} MOVE {moves[-1]['san']} -> {fen}", flush=True)
        n += 1
        state.update(ok=True, fen=fen, moves=moves[-20:], n=n, seconds=round(time.time() - t0, 2),
                     still_cost=round(still, 2), best=dict(uci=best[1], cost=round(best[0], 2)), candidate=cand, streak=streak,
                     fused={s: dict(letter=v[0], score=v[1], votes=v[2]) for s, v in r["fused"].items()},
                     per_cam={c: {s: dict(letter=v[0], conf=round(v[1], 2)) for s, v in rd.items()} for c, rd in r["per_cam"].items()},
                     why=r["why"], cams=sorted(imgs))
        write(state)
        time.sleep(max(0.2, a.period - (time.time() - t0)))


if __name__ == "__main__":
    main()
