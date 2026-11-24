"""Pick real games for the IK-teaches-VLA dataset from the Lichess open database (CC0: "Database exports are released under the
Creative Commons CC0 license", https://database.lichess.org/, checked 2026-11-19).

Strong games (both players >= --min-elo), not bullet, full length, no abandonment; one pass over the monthly dump(s). Picks
`--n` games stratified over the ECO letter A-E, with at least 2 castles in the played prefix, and reserves a few games with a
promotion or an en passant capture (their prefix is cut two plies after the event so the dataset sees it without playing 100 plies).
Writes <out>/games/g###.pgn (headers + moves, prefix only), <out>/games.json (source URL, ECO, plies, special events).

  chess-bot/.venv/bin/python src/ikteach/select_games.py --pgn dump1.pgn dump2.pgn --out data/ikteach/plan --n 30
"""
import argparse
import json
import random
from pathlib import Path

import chess
import chess.pgn


def scan(paths, min_elo, min_plies, limit):
    for path in paths:
        with open(path, encoding="utf-8", errors="replace") as f:
            while True:
                g = chess.pgn.read_game(f)
                if g is None:
                    break
                h = g.headers
                try:
                    if min(int(h["WhiteElo"]), int(h["BlackElo"])) < min_elo:
                        continue
                except (KeyError, ValueError):
                    continue
                if "Bullet" in h.get("Event", "") or h.get("Termination") != "Normal":
                    continue
                mv = list(g.mainline_moves())
                if len(mv) < min_plies:
                    continue
                yield g, mv
                limit -= 1
                if limit <= 0:
                    return


def events(mv):
    b = chess.Board()
    castles, promo, ep = [], None, None
    for i, m in enumerate(mv):
        if b.is_castling(m):
            castles.append(i + 1)
        if m.promotion and promo is None:
            promo = i + 1
        if b.is_en_passant(m) and ep is None:
            ep = i + 1
        b.push(m)
    return castles, promo, ep


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pgn", nargs="+", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--min-elo", type=int, default=2100)
    ap.add_argument("--min-plies", type=int, default=40)
    ap.add_argument("--prefix-plies", type=int, default=56)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    cands = []
    for g, mv in scan(a.pgn, a.min_elo, a.min_plies, 10**9):
        castles, promo, ep = events(mv)
        cands.append((g, mv, castles, promo, ep))
    print(len(cands), "candidate games;", sum(c[3] is not None for c in cands), "with a promotion,", sum(c[4] is not None for c in cands), "with en passant")
    rng = random.Random(a.seed)
    rng.shuffle(cands)
    picked, used = [], set()

    def take(pred, k):
        for c in cands:
            if len([p for p in picked]) >= a.n or k == 0:
                return
            if id(c) in used or not pred(c):
                continue
            picked.append(c)
            used.add(id(c))
            k -= 1
    take(lambda c: c[3] is not None and c[3] <= 90, 2)                    # promotion
    take(lambda c: c[4] is not None and c[4] <= 90, 2)                    # en passant
    per = {k: a.n // 5 for k in "ABCDE"}
    for letter in "ABCDE":
        take(lambda c, L=letter: c[0].headers.get("ECO", "?")[0] == L and len([x for x in c[2] if x <= a.prefix_plies]) >= 2, per[letter])
    take(lambda c: len([x for x in c[2] if x <= a.prefix_plies]) >= 2, a.n - len(picked))
    (a.out / "games").mkdir(parents=True, exist_ok=True)
    index = []
    for i, (g, mv, castles, promo, ep) in enumerate(picked):
        cut = a.prefix_plies
        for ev in (promo, ep):
            if ev:
                cut = max(cut, min(ev + 2, 90))
        cut = min(cut, len(mv))
        game = chess.pgn.Game()
        game.headers.update({k: v for k, v in g.headers.items() if k in ("Event", "Site", "White", "Black", "WhiteElo", "BlackElo", "ECO", "Opening", "UTCDate", "TimeControl")})
        game.headers["Result"] = "*"
        node = game
        for m in mv[:cut]:
            node = node.add_variation(m)
        name = f"g{i:03d}"
        (a.out / "games" / f"{name}.pgn").write_text(str(game) + "\n")
        index.append(dict(name=name, site=g.headers.get("Site"), eco=g.headers.get("ECO"), opening=g.headers.get("Opening"), plies=cut,
                          castles=[c for c in castles if c <= cut], promotion=promo if promo and promo <= cut else None,
                          en_passant=ep if ep and ep <= cut else None, white_elo=g.headers.get("WhiteElo"), black_elo=g.headers.get("BlackElo")))
    json.dump(dict(license="CC0, Lichess open database exports (https://database.lichess.org/), checked 2026-11-19", min_elo=a.min_elo, games=index),
              open(a.out / "games.json", "w"), indent=1)
    print(len(index), "games,", sum(x["plies"] for x in index), "plies in total;",
          sum(1 for x in index if x["promotion"]), "with promotion;", sum(1 for x in index if x["en_passant"]), "with en passant;",
          sum(len(x["castles"]) for x in index), "castles")


if __name__ == "__main__":
    main()
