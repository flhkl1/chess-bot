#!/usr/bin/env python3
"""Index a folder of PGN files into the game list the long arm replays on the real board (2026-12-03): one JSON line per game with its
tags, the moves in UCI, and what the robot will have to do in it (captures, castles, en passant, promotions and to what, the most pieces
off the board at once). Games shorter than --min-plies (forfeits, stubs) and games from a set-up position are left out.

  python -I scripts/long_arm/games_index.py data/games_raw/pgnmentor_wc --source "pgnmentor.com World Championship matches" \
      --out ik_chess/games/world_championships.jsonl
Run with -I on downloaded files (untrusted text: python-chess parses it, nothing in it is executed).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import chess
import chess.pgn


def features(game):
    b = game.board()
    caps = castles = ep = 0
    promos = []
    off_max = 0
    uci = []
    for mv in game.mainline_moves():
        if not b.is_legal(mv):
            return None
        if b.is_capture(mv):
            caps += 1
            ep += int(b.is_en_passant(mv))
        castles += int(b.is_castling(mv))
        if mv.promotion:
            promos.append(chess.piece_symbol(mv.promotion))
        uci.append(mv.uci())
        b.push(mv)
        off_max = max(off_max, 32 - len(b.piece_map()))
    return dict(uci=uci, plies=len(uci), captures=caps, castles=castles, en_passant=ep, promotions=promos, max_off_board=off_max,
                final_fen=b.fen(), outcome=(b.outcome().result() if b.outcome() else None))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--source", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--min-plies", type=int, default=20)
    a = ap.parse_args(argv)
    rows, skipped = [], []
    for f in sorted(Path(a.folder).glob("*.pgn")):
        with open(f, encoding="latin-1") as fh:
            k = 0
            while True:
                g = chess.pgn.read_game(fh)
                if g is None:
                    break
                k += 1
                h = g.headers
                gid = f"{f.stem}#{k}"
                if "FEN" in h or h.get("SetUp") == "1":
                    skipped.append((gid, "set-up position"))
                    continue
                if g.errors:
                    skipped.append((gid, f"parse errors: {g.errors[0]}"))
                    continue
                ft = features(g)
                if ft is None:
                    skipped.append((gid, "illegal move"))
                    continue
                if ft["plies"] < a.min_plies:
                    skipped.append((gid, f"{ft['plies']} plies"))
                    continue
                rows.append(dict(id=gid, source=a.source, file=f.name, event=h.get("Event", ""), site=h.get("Site", ""), date=h.get("Date", ""),
                                 round=h.get("Round", ""), white=h.get("White", ""), black=h.get("Black", ""), result=h.get("Result", ""),
                                 white_elo=h.get("WhiteElo", ""), black_elo=h.get("BlackElo", ""), eco=h.get("ECO", ""), **ft))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, "w") as o:
        for r in rows:
            o.write(json.dumps(r) + "\n")
    n = len(rows)
    pl = sorted(r["plies"] for r in rows)
    print(f"{n} games -> {a.out}; skipped {len(skipped)}: {skipped[:6]}{' ...' if len(skipped) > 6 else ''}")
    if n:
        print(f"plies: median {pl[n // 2]}, max {pl[-1]}, total {sum(pl)}; captures {sum(r['captures'] for r in rows)}, castles "
              f"{sum(r['castles'] for r in rows)}, en passant {sum(r['en_passant'] for r in rows)}, promotions "
              f"{sum(len(r['promotions']) for r in rows)} ({sorted(set(p for r in rows for p in r['promotions']))}); "
              f"most pieces off the board at once: {max(r['max_off_board'] for r in rows)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
