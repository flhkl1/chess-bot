# ruff: noqa
"""PGN <-> video alignment and per-frame acceptance (design: RESULTS.md 2026-11-17 HARVEST).
  python align.py --reads reads.jsonl --pgn a.pgn[,b.pgn] --out acc.jsonl [--video ID] [--minwin 5]
Per game: positions after every ply (64 labels, r*8+f). Per frame: for every non-overlay candidate x 4 rotations the number of squares where the 13-class read equals the position
(emission). Viterbi over plies (monotone, skipping costly), evidence summed over frames. The best game must beat the second by a margin. Then per-frame acceptance rules."""
import argparse, io, json, sys
import chess, chess.pgn
import numpy as np

MINAGREE = 62  # raised from 60: the user labelled 26 frames at agree 60-61, 10 had a PGN-label error (incl. squares where the real position differs from the game record)
CH = {c: i + 1 for i, c in enumerate("PNBRQKpnbrqk")}


def pos_labels(b):
    y = np.zeros(64, int)
    for sq, p in b.piece_map().items():
        y[sq] = CH[p.symbol()]  # python-chess square 0 = a1, 8 = a2: same r*8+f
    return y


def load_games(paths):
    games = []
    for p in paths:
        if p.endswith(".json"):  # overlay chains (overlay_chain.py)
            for g in json.load(open(p))["chains"]:
                games.append({"name": g["name"], "pos": np.array(g["pos"]), "fen": [f + " w - - 0 1" if False else f for f in g["fen"]], "src": p})
            continue
        s = open(p).read()
        f = io.StringIO(s)
        while True:
            g = chess.pgn.read_game(f)
            if g is None:
                break
            b = g.board(); P = [pos_labels(b)]; F = [b.board_fen()]
            for m in g.mainline_moves():
                b.push(m); P.append(pos_labels(b)); F.append(b.board_fen())
            games.append({"name": f"{g.headers.get('White')}-{g.headers.get('Black')} {g.headers.get('Round')}", "pos": np.array(P), "fen": F, "src": p})
    return games


def flatten(games):
    pos = np.concatenate([g["pos"] for g in games]); gid = np.concatenate([[k] * len(g["pos"]) for k, g in enumerate(games)])
    ply = np.concatenate([np.arange(len(g["pos"])) for g in games]); fen = [f for g in games for f in g["fen"]]
    return pos, gid, ply, fen


def emissions(frames, pos, roi=None):
    """per frame None or (A (C*4,S) piece agreement, O occupancy agreement, cands)"""
    out = []
    for fr in frames:
        cs = [c for c in fr["cands"] if not c["overlay"] and not (roi and roi[0] <= np.mean(c["quad"], 0)[0] <= roi[2] and roi[1] <= np.mean(c["quad"], 0)[1] <= roi[3])]
        if not cs:
            out.append(None); continue
        R = np.array([r for c in cs for r in c["reads"]])
        A = (R[:, None, :] == pos[None]).sum(-1)
        O = ((R[:, None, :] > 0) == (pos[None] > 0)).sum(-1)
        out.append((A, O, cs))
    return out


def viterbi(E, gid, flat=-22.0, lam=1.0, up1=0.4, upk=1.5, switch=10.0, maxj=12):
    """states = (game, ply) flattened. stay free, advance j within a game costs up1+upk*(j-1), switching game costs `switch` (any ply). Frames that fit no state are flat."""
    n, S = len(E), len(gid)
    ll = np.zeros((n, S))
    for i, e in enumerate(E):
        if e is not None:
            ll[i] = np.maximum(-lam * (64 - e[0].max(0)), flat)
    D = np.zeros((n, S)); B = np.zeros((n, S), int)
    D[0] = ll[0]
    for i in range(1, n):
        prev = D[i - 1]
        best = prev.copy(); arg = np.arange(S)
        a = int(prev.argmax()); sw = prev[a] - switch
        m = sw > best; best[m] = sw; arg[m] = a
        for j in range(1, maxj):
            c = prev[:-j] - (up1 + upk * (j - 1))
            ok = (gid[:-j] == gid[j:]) & (c > best[j:])
            idx = np.nonzero(ok)[0]
            best[j:][idx] = c[idx]; arg[j:][idx] = idx
        D[i] = best + ll[i]; B[i] = arg
    p = int(D[-1].argmax()); sc = float(D[-1][p]); path = [p]
    for i in range(n - 1, 0, -1):
        p = int(B[i][p]); path.append(p)
    return path[::-1], sc


def accept(frames, E, path, pos, gid, ply, minwin=3, near=120):
    res = []
    n = len(frames)
    t = [int(f["id"][:6]) if f["id"][:6].isdigit() else i for i, f in enumerate(frames)]
    S = len(path)
    fit = np.zeros(n, bool)
    for i in range(n):
        if E[i] is not None:
            fit[i] = E[i][0][:, path[i]].max() >= 58
    for i, fr in enumerate(frames):
        s = path[i]
        r = {"id": fr["id"], "state": s, "game": int(gid[s]), "ply": int(ply[s]), "ok": False, "why": "no_board"}
        res.append(r)
        if E[i] is None:
            continue
        A, O, cs = E[i]
        ci = int(A[:, s].argmax()); a = int(A[ci, s]); o = int(O[ci, s])
        c, k = divmod(ci, 4)
        r.update(agree=a, occ=o, cand=c, k=k, why="low_agree")
        r["corners"] = np.roll(np.array(cs[c]["quad"]), -k, axis=0).tolist(); r["read"] = cs[c]["reads"][k]; r["inliers"] = cs[c]["inliers"]; r["rms"] = cs[c]["rms"]
        if a < MINAGREE or o < 62:
            continue
        rot = sorted(A[c * 4 : c * 4 + 4, s])[::-1]
        r["rot_margin"] = int(rot[0] - rot[1])
        r["fit"] = bool(fit[i])
        if rot[0] - rot[1] < 6:
            r["why"] = "ambiguous_rotation"; continue
        other = (pos != pos[s][None]).any(1)  # every state (any game, any ply) whose position differs
        r["ply_margin"] = int(a - A[ci][other].max()) if other.any() else 99
        if r["ply_margin"] < 1:
            r["why"] = "neighbour_ply"; continue
        j0 = i
        while j0 > 0 and (pos[path[j0 - 1]] == pos[s]).all(): j0 -= 1
        j1 = i
        while j1 < n - 1 and (pos[path[j1 + 1]] == pos[s]).all(): j1 += 1
        before = [j for j in range(j0, i) if fit[j] and t[i] - t[j] <= near]
        after = [j for j in range(i + 1, j1 + 1) if fit[j] and t[j] - t[i] <= near]
        r["seg"] = j1 - j0 + 1
        if not before or not after or j1 - j0 + 1 < minwin:
            r["why"] = "dwell"; continue
        r["ok"] = True; r["why"] = "accepted"
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--reads", required=True); ap.add_argument("--pgn", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--minwin", type=int, default=3); ap.add_argument("--roi", default=None)
    a = ap.parse_args()
    frames = sorted((json.loads(l) for l in open(a.reads)), key=lambda r: r["id"])
    games = load_games(a.pgn.split(","))
    pos, gid, ply, fen = flatten(games)
    roi = [float(x) for x in a.roi.split(",")] if a.roi else None
    E = emissions(frames, pos, roi)
    if len(games) > 40:  # many games (Olympiad, opens): keep the games that match some frame at >= 59 squares in >= 3 frames, then redo the Viterbi on those only (memory)
        starts = np.r_[0, np.nonzero(np.diff(gid))[0] + 1]
        hits = np.zeros(len(games), int)
        for e in E:
            if e is not None:
                hits += np.maximum.reduceat(e[0].max(0), starts) >= 59
        keep = [k for k in range(len(games)) if hits[k] >= 3] or list(range(len(games)))
        print("games kept for Viterbi:", len(keep), "of", len(games), file=sys.stderr)
        games = [games[k] for k in keep]
        pos, gid, ply, fen = flatten(games)
        E = emissions(frames, pos, roi)
    path, sc = viterbi(E, gid)
    from collections import Counter
    use = Counter(int(gid[s]) for s, e in zip(path, E) if e is not None and e[0][:, s].max() >= 60)
    print("frames fitting each game:", {games[g]["name"]: c for g, c in use.most_common()}, file=sys.stderr)
    res = accept(frames, E, path, pos, gid, ply, a.minwin)
    print(Counter(r["why"] for r in res), file=sys.stderr)
    with open(a.out, "w") as f:
        for r in res:
            r.update(gname=games[r["game"]]["name"], fen=fen[r["state"]], pgn=games[r["game"]]["src"])
            f.write(json.dumps(r) + "\n")
