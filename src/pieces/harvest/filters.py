# ruff: noqa
"""Post-alignment filters against analysis/demo boards, other boards and time-inconsistent matches (user finding on 4XWUPJibtvg t~1690-1715).
  python filters.py --acc a_acc.jsonl --out a_filt.jsonl [--report]     (a row that was ok and fails a filter gets ok=False, why=f_*)
1. f_clock    temporal consistency: per game, video time t ~ a + elapsed(ply) (elapsed from the PGN %clk comments (+increment) when present, else only a rate bound).
              a = median(t - elapsed) over the fitting frames; reject residual > TOL s. Always: ply must not decrease against the previous fitting frame, and may not advance faster than 1 ply / 1.5 s.
2. f_board    board identity: the matched quad is clustered by (centre, size) over the video; clusters holding < 10 % of the biggest cluster's accepted frames (and < 4 frames) are another board / scale / studio shot.
3. f_variation  the read matches a position reached from the game position (ply-1..ply+1) by 1-2 legal moves NOT in the game (a variation / analysis) better than it matches the game position.
"""
import argparse, io, json, os, re, sys
from collections import Counter
import chess, chess.pgn
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from align import pos_labels

TOL = 75.0
_G = {}


def game_info(pgn, name):
    """-> dict(fens[], elapsed[] or None, boards[]) for the game 'White-Black Round' in the pgn file"""
    if pgn not in _G:
        f = io.StringIO(open(pgn).read()); gs = {}
        while True:
            g = chess.pgn.read_game(f)
            if g is None:
                break
            b = g.board(); fens = [b.board_fen()]; moves = []; clk = []
            for nd in g.mainline():
                moves.append(nd.move); clk.append(nd.clock())
            tc = g.headers.get("TimeControl", ""); inc = float(tc.split("+")[1]) if re.fullmatch(r"\d+\+\d+", tc) else None  # unknown increment: elapsed time is not recoverable, skip the clock fit
            el = None
            if inc is not None and len(clk) > 4 and sum(c is not None for c in clk) >= 0.8 * len(clk):
                el = [0.0]; last = {}
                for i, c in enumerate(clk):
                    side = i % 2
                    prev = last.get(side)
                    dt = (prev - c + inc) if (prev is not None and c is not None) else 0.0
                    last[side] = c if c is not None else prev
                    el.append(el[-1] + max(dt, 0.0))
            start = g.board()
            for m in moves:
                b.push(m); fens.append(b.board_fen())
            gs[f"{g.headers.get('White')}-{g.headers.get('Black')} {g.headers.get('Round')}"] = {"fens": fens, "el": el, "moves": moves, "start": start}
        _G[pgn] = gs
    return _G[pgn][name]


def variation(r, gi):
    """True if a legal 1-2 move continuation (not a game position) from the game position explains the read better than the game position."""
    R = np.array(r["read"]); p = r["ply"]; base = int((R == pos_labels(chess.Board(r["fen"] + " w - - 0 1"))).sum())
    if base >= 64:
        return False
    gset = set(gi["fens"])
    b0 = gi["start"].copy()
    boards = []
    for i, m in enumerate(gi["moves"][: p + 1]):
        if i >= p - 1:
            boards.append(b0.copy())
        b0.push(m)
    if p + 1 > len(gi["moves"]):
        boards.append(b0.copy())
    else:
        boards.append(b0.copy()) if len(boards) < 3 else None
    seen = set()
    for b in boards:
        for m1 in list(b.legal_moves):
            b.push(m1)
            for d2 in (False, True):
                if d2:
                    for m2 in list(b.legal_moves):
                        b.push(m2)
                        f = b.board_fen()
                        if f not in gset and f not in seen:
                            seen.add(f)
                            if int((R == pos_labels(b)).sum()) > base and int((R == pos_labels(b)).sum()) >= 60:
                                b.pop(); b.pop(); return True
                        b.pop()
                else:
                    f = b.board_fen()
                    if f not in gset and f not in seen:
                        seen.add(f)
                        if int((R == pos_labels(b)).sum()) > base and int((R == pos_labels(b)).sum()) >= 60:
                            b.pop(); return True
            b.pop()
    return False


def apply(rows, W=None):
    """rows: acc rows (sorted by id). Mutates ok/why. Returns Counter of what each filter removed (among rows that were ok)."""
    rm = Counter(); acc0 = sum(r["ok"] for r in rows)
    t = lambda r: int(r["id"][:6]) if r["id"][:6].isdigit() else 0
    # 2. board identity
    okr = [r for r in rows if r["ok"]]
    cl = []  # [centre, size, rows]
    for r in sorted(okr, key=lambda r: r["id"]):
        q = np.array(r["corners"]); c = q.mean(0); s = np.sqrt(abs(0.5 * np.abs((q[1] - q[0])[0] * (q[3] - q[0])[1] - (q[1] - q[0])[1] * (q[3] - q[0])[0] + (q[3] - q[2])[0] * (q[1] - q[2])[1] - (q[3] - q[2])[1] * (q[1] - q[2])[0]))) + 1e-9
        w = max(q[:, 0].max() - q[:, 0].min(), 1)
        for k in cl:
            if np.linalg.norm(c - k[0]) < 0.35 * k[1] and 0.75 < s / k[1] < 1.33:
                k[2].append(r); break
        else:
            cl.append([c, s, [r]])
    if cl:
        big = max(len(k[2]) for k in cl)
        for k in cl:
            if len(k[2]) < 0.1 * big and len(k[2]) < 4:
                for r in k[2]:
                    r["ok"] = False; r["why"] = "f_board"; rm["f_board"] += 1
    # 1. clock / temporal
    by = {}
    for r in rows:
        if r["ok"]:
            by.setdefault((r["pgn"], r["gname"]), []).append(r)
    for (pgn, name), rs in by.items():
        try:
            gi = game_info(pgn, name)
        except Exception:
            continue
        el = gi["el"]
        mid = [r for r in rs if 0 < r["ply"] < len(gi["fens"]) - 1]  # the start / final position stays on the board for an unbounded time
        if el is not None and len(mid) >= 4:
            off = np.median([t(r) - el[min(r["ply"], len(el) - 1)] for r in mid])
            for r in mid:
                if abs(t(r) - el[min(r["ply"], len(el) - 1)] - off) > TOL:
                    r["ok"] = False; r["why"] = "f_clock"; rm["f_clock"] += 1
    prev = {}
    for r in sorted((r for r in rows if r["ok"]), key=lambda r: r["id"]):
        k = (r["pgn"], r["gname"]); p = prev.get(k)
        if r["ply"] == 0:
            continue
        if p is not None and (r["ply"] < p["ply"] or (r["ply"] - p["ply"]) > (t(r) - t(p)) / 1.5 + 1):
            r["ok"] = False; r["why"] = "f_clock"; rm["f_clock"] += 1; continue
        prev[k] = r
    # 3. variations
    for r in rows:
        if r["ok"]:
            try:
                gi = game_info(r["pgn"], r["gname"])
                if variation(r, gi):
                    r["ok"] = False; r["why"] = "f_variation"; rm["f_variation"] += 1
            except Exception:
                pass
    return rm, acc0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--acc", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = sorted((json.loads(l) for l in open(a.acc)), key=lambda r: r["id"])
    rm, n0 = apply(rows)
    print(os.path.basename(a.acc), "accepted before", n0, "after", sum(r["ok"] for r in rows), "removed", dict(rm), file=sys.stderr)
    with open(a.out, "w") as f:
        for r in rows: f.write(json.dumps(r) + "\n")
