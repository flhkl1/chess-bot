#!/usr/bin/env python3
"""Stockfish evaluation for the Observe tab. observe.py starts this while the tab's "Stockfish" toggle is on, as
`nice -n 15 <chess-bot-ik-real venv python> sf_eval.py` (that venv has python-chess), and stops it when the toggle goes off.

One engine process for the helper's whole life (Threads 1, Hash 32, UCI_LimitStrength at UCI_Elo 2500), one search per request.
stdin: one JSON request per line {"id": N, "fen": FEN}. stdout: {"ready": true, "engine": NAME} once, then one JSON answer per
request: the evaluation of the engine's top line (centipawns from White's view or mate-in-N, depth, a PV of PV_N moves in SAN) and
the move the 2500-Elo engine picks from that same search (it can differ from the top line's first move). EOF on stdin quits.

    echo '{"id": 1, "fen": "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1"}' | python sf_eval.py   # by hand
"""
import json
import os
import sys
import time
from pathlib import Path

import chess
import chess.engine

ENGINE = os.environ.get("SF_PATH", str(Path.home() / "Desktop/chess/chess-bot/third_party/stockfish/usr/games/stockfish"))
ELO = int(os.environ.get("SF_ELO", "2500"))
THINK_S = float(os.environ.get("SF_THINK_S", "1.0"))
PV_N = 5


def san_line(board, moves):
    b, out = board.copy(stack=False), []
    for m in moves:
        if m not in b.legal_moves:
            break
        out.append(b.san(m))
        b.push(m)
    return out


def evaluate(eng, fen):
    board = chess.Board(fen)
    out = {"fen": fen, "turn": "w" if board.turn else "b"}
    if not board.is_valid():
        return {**out, "ok": False, "err": f"not a legal position ({board.status()!r})"}
    if board.is_game_over():
        o = board.outcome()
        return {**out, "ok": True, "over": o.result(), "why": o.termination.name.lower(), "cp": None,
                "mate": 0 if o.winner is not None else None, "depth": 0, "pv_san": [], "pv_uci": []}
    t0 = time.monotonic()
    with eng.analysis(board, chess.engine.Limit(time=THINK_S), info=chess.engine.INFO_ALL) as an:
        best = an.wait()
        lines = [x for x in an.multipv if x.get("pv")]
    top = lines[0] if lines else {}
    sc = top.get("score")
    w = sc.white() if sc is not None else None
    pv = list(top.get("pv") or [])[:PV_N]
    move = best.move if best else None
    return {**out, "ok": True, "cp": w.score() if w is not None and not w.is_mate() else None,
            "mate": w.mate() if w is not None and w.is_mate() else None, "depth": top.get("depth"), "seldepth": top.get("seldepth"),
            "nodes": top.get("nodes"), "secs": round(time.monotonic() - t0, 2),
            "best_uci": move.uci() if move else None, "best_san": board.san(move) if move and move in board.legal_moves else None,
            "pv_uci": [m.uci() for m in pv], "pv_san": san_line(board, pv), "lines": len(lines), "elo": ELO}


def main():
    eng = chess.engine.SimpleEngine.popen_uci(ENGINE)          # the engine inherits this process's niceness
    try:
        eng.configure({"Threads": 1, "Hash": 32, "UCI_LimitStrength": True, "UCI_Elo": ELO})
        print(json.dumps({"ready": True, "engine": eng.id.get("name", "engine"), "elo": ELO, "think_s": THINK_S}), flush=True)
        for line in sys.stdin:
            try:
                req = json.loads(line)
            except ValueError:
                continue
            try:
                ans = evaluate(eng, req["fen"])
            except chess.engine.EngineTerminatedError:
                raise
            except Exception as e:  # noqa: BLE001
                ans = {"fen": req.get("fen"), "ok": False, "err": repr(e)[:200]}
            print(json.dumps({"id": req.get("id"), "t": round(time.time(), 2), **ans}), flush=True)
    finally:
        try:
            eng.quit()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
