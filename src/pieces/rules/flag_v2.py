# ruff: noqa: SIM115
"""Part 3E: illegal-move flag v2 and game-level error propagation (see RESULTS.md 2026-11-16 ILLEGAL-MOVE FLAG v2).  python flag_v2.py"""
import json
import sys

import chess
import numpy as np

sys.path.insert(0, "src/pieces/rules")
sys.path.insert(0, "src/pieces/multiset")
import move_reader as MR
import run_rules as RR
from label_frames import fen_labels

R = json.load(open("results/pieces/rules/rules_eval.json"))
T, COL = R["fit"]["T"], R["fit"]["colour"]
acc_ids = RR.acc_ids
rng = np.random.default_rng(0)


def cls3(A):
    P = MR.p13(A, T, COL)
    return np.stack([P[:, 0], P[:, 1:7].sum(1), P[:, 7:13].sum(1)], 1).argmax(1)


def c3_of(y):
    return np.where(y == 0, 0, np.where(y <= 6, 1, 2))


def d_star(rt, rn, ys):
    """rt, rn: 3-class reads of frames t, t+1 (64,); ys: (m,64) label arrays of the position after each legal move; cb = class of the believed position"""
    return None


def dstar(cb, rt, rn, Y):
    ca = c3_of(Y)  # (m,64)
    exp_changed = ca != cb[None, :]
    obs_changed = (rt != rn)[None, :]
    mism = np.where(exp_changed, (~obs_changed) | (rn[None, :] != ca), obs_changed)
    d = mism.sum(1)
    return int(d.min()), int(d.argmin())


def legal_Y(board):
    mv = MR.legal_moves(board)
    Y = []
    for m in mv:
        b2 = board.copy(stack=False)
        b2.push(m)
        Y.append(MR.labels_of(b2))
    return mv, (np.array(Y) if Y else np.zeros((0, 64), int))


def pair_reads(p):
    return cls3(p["ra"]["A"][p["kt"]]), cls3(p["rb"]["A"][p["kn_align"]])


def evaluate_pair(p):
    """returns dict with d* for: true, out_of_turn, illegal_piece"""
    a = p["a"]
    rt, rn = pair_reads(p)
    bd = MR.board_from(a["fen"], a["ply"])
    y0 = MR.labels_of(bd)
    cb = c3_of(y0)
    out = {}
    out["true"] = dstar(cb, rt, rn, p["Y"])[0] if len(p["Y"]) else None
    # case 1: wrong side to move
    bw = MR.board_from(a["fen"], a["ply"] + 1)
    _, Yw = legal_Y(bw)
    out["turn"] = dstar(cb, rt, rn, Yw)[0] if len(Yw) else None
    # case 2: relabel the moving piece
    tl = (p["Y"] == p["target"]).all(1) if len(p["Y"]) else np.zeros(0, bool)
    out["piece"] = None
    if tl.any():
        mv = MR.legal_moves(bd)
        m = mv[int(np.argmax(tl))]
        pc = bd.piece_at(m.from_square)
        if pc and pc.piece_type != chess.KING:
            types = [t for t in (chess.PAWN, chess.KNIGHT, chess.BISHOP, chess.ROOK, chess.QUEEN) if t != pc.piece_type]
            rng.shuffle(types)
            for t in types:
                b2 = bd.copy(stack=False)
                b2.set_piece_at(m.from_square, chess.Piece(t, pc.color))
                if t == chess.PAWN and chess.square_rank(m.from_square) in (0, 7):
                    continue
                mv2, Y2 = legal_Y(b2)
                if not any(x.from_square == m.from_square and x.to_square == m.to_square for x in mv2) and len(Y2):
                    out["piece"] = dstar(c3_of(MR.labels_of(b2)), rt, rn, Y2)[0]
                    break
    return out


def run(pairs, k=None):
    res = []
    for p in pairs:
        if p.get("fail") or len(p["Y"]) == 0:
            continue
        gp = p["b"]["ply"] - p["a"]["ply"]
        if gp == 1:
            res.append(("single", p, evaluate_pair(p)))
        else:
            rt, rn = pair_reads(p)
            bd = MR.board_from(p["a"]["fen"], p["a"]["ply"])
            cb = c3_of(MR.labels_of(bd))
            res.append(("jump", p, {"jump": dstar(cb, rt, rn, p["Y"])[0]}))
    return res


def wil(k, n, z=1.96):
    if n == 0:
        return "-"
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return f"{100 * p:.1f}% ({100 * (c - h):.0f}-{100 * (c + h):.0f}) [{k}/{n}]"


def game_runs(src, k):
    """follow consecutive single-ply runs of the test games on the reader's own moves"""
    test = RR.load(src, "test")
    by = {}
    for p in test:
        by.setdefault((p["a"]["video_id"], p["a"]["game"]), []).append(p)
    firsts, caught, runs = [], 0, 0
    for key, ps in by.items():
        ps = sorted((p for p in ps if p["b"]["ply"] - p["a"]["ply"] == 1), key=lambda p: p["a"]["ply"])  # a jump pair ends a run
        i = 0
        while i < len(ps):
            run_ = [ps[i]]
            while i + 1 < len(ps) and ps[i + 1]["a"]["ply"] == ps[i]["b"]["ply"] and ps[i + 1]["a"]["id"] == ps[i]["b"]["id"]:
                i += 1
                run_.append(ps[i])
            i += 1
            if len(run_) < 2:
                continue
            runs += 1
            believed = MR.board_from(run_[0]["a"]["fen"], run_[0]["a"]["ply"])
            n_ok, err, flagged = 0, None, False
            for p in run_:
                if p.get("fail") or p.get("rb") is None:
                    err, flagged = "nobox", False
                    break
                mv, Y = legal_Y(believed)
                if not len(Y):
                    err = "nolegal"
                    break
                P = MR.p13(p["rb"]["A"][p["kn_align"]], T, COL)
                lp = np.log(P)
                ll = lp[np.arange(64)[None, :], Y].sum(1)
                bi = int(ll.argmax())
                rt = cls3(p["ra"]["A"][p["kt"]])
                rn = cls3(p["rb"]["A"][p["kn_align"]])
                ds, _ = dstar(c3_of(MR.labels_of(believed)), rt, rn, Y)
                ok = bool((Y[bi] == p["target"]).all())
                if ok:
                    n_ok += 1
                    believed.push(mv[bi])
                else:
                    err, flagged = "wrong", ds >= k
                    break
            firsts.append((n_ok, err, flagged, len(run_)))
    return firsts, runs


if __name__ == "__main__":
    train = []
    for src in ("yunker", "chessflow"):
        train += RR.load(src, "train", set(json.load(open(f"data/pieces/multiset/rows/{src}_calib_videos.json"))))
    rt_ = run(train)
    dtrue = np.array([r[2]["true"] for r in rt_ if r[0] == "single" and r[2]["true"] is not None])
    k_all = next(kk for kk in range(1, 64) if (dtrue >= kk).mean() <= 0.05)
    dacc = np.array([r[2]["true"] for r in rt_ if r[0] == "single" and r[2]["true"] is not None and acc_ids.get(r[1]["a"]["id"]) and acc_ids.get(r[1]["b"]["id"])])
    k_acc = next(kk for kk in range(1, 64) if (dacc >= kk).mean() <= 0.05)
    print("train true moves (all): share with d* >= 1/2/3/4/5:", [round(float((dtrue >= j).mean()), 3) for j in range(1, 6)], "-> k_all =", k_all)
    print("train true moves (both frames validator-accepted, n=%d): share with d* >= 1/2/3/4/5:" % len(dacc), [round(float((dacc >= j).mean()), 3) for j in range(1, 6)], "-> k_acc =", k_acc)
    out = {"k_all": k_all, "k_acc": k_acc, "train_share_all": [float((dtrue >= j).mean()) for j in range(1, 8)], "train_share_acc": [float((dacc >= j).mean()) for j in range(1, 8)]}
    for src in ("yunker", "chessflow"):
        test = RR.load(src, "test")
        for subset in ("all", "accepted"):
            k = k_all if subset == "all" else k_acc
            sel = [p for p in test if subset == "all" or (acc_ids.get(p["a"]["id"]) and acc_ids.get(p["b"]["id"]))]
            res = run(sel)
            S = [r[2] for r in res if r[0] == "single"]
            J = [r[2]["jump"] for r in res if r[0] == "jump"]
            cell = {}
            for name in ("true", "turn", "piece"):
                v = [s[name] for s in S if s[name] is not None]
                cell[name] = [int(sum(x >= k for x in v)), len(v)]
            cell["jump"] = [int(sum(x >= k for x in J)), len(J)]
            curve = {}
            for kk in (1, 2, 3, 4, 5, 6, 8, 12, 23, 27):
                row = {}
                for name in ("true", "turn", "piece"):
                    v = [x[name] for x in S if x[name] is not None]
                    row[name] = round(100 * sum(a >= kk for a in v) / max(len(v), 1), 1)
                row["jump"] = round(100 * sum(a >= kk for a in J) / max(len(J), 1), 1)
                curve[kk] = row
            cell["curve"] = curve
            print("   curve (k: false alarm / out-of-turn / illegal piece / jump hit %):", {kk: (r["true"], r["turn"], r["piece"], r["jump"]) for kk, r in curve.items()})
            out[f"{src}|{subset}"] = cell
            print(f"{src} {subset} (k={k}): FA(true moves) {wil(*cell['true'])} | out-of-turn hits {wil(*cell['turn'])} | illegal-piece hits {wil(*cell['piece'])} | jump hits {wil(*cell['jump'])}")
        firsts, runs = game_runs(src, k_acc)
        ff = [f for f in firsts]
        nok = np.array([f[0] for f in ff])
        wrong = [f for f in ff if f[1] == "wrong"]
        out[f"{src}|game"] = {"runs": runs, "first_error_plies_dist": np.bincount(np.minimum(nok, 20)).tolist(), "median_ok_plies_before_first_error": float(np.median(nok)) if len(nok) else None, "runs_ending_in_wrong": len(wrong), "first_errors_flagged": int(sum(f[2] for f in wrong)), "runs_censored": len(ff) - len(wrong)}
        print(src, "game level: runs", runs, "runs with a first error", len(wrong), "flag catches", sum(f[2] for f in wrong), "| median correct plies before first error", np.median(nok), "| distribution (0..20+):", np.bincount(np.minimum(nok, 20)).tolist())
    json.dump(out, open("results/pieces/rules/flag_v2.json", "w"), indent=1)
