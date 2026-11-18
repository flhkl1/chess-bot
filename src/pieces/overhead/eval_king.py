# ruff: noqa: SIM115
"""Part 1, step 3: king check and MOVE DETECTION on Kripner's overhead frames from the probability files of score.py.
Definitions: square index r*8+f, name 'abcdefgh'[f]+str(r+1); p_occ = 1 - P(empty). first frame: king on moves.json source; last frame: on target.
Per frame: king's square called occupied (p_occ > 0.5); most-occupied square == king's square; false-occupied squares per frame (other squares with p_occ > 0.5, files a-f only and all);
king type (argmax over the 6 types at the king's square == K) and colour (lum head > 0.475 = white; the lone king is white on every contact sheet we looked at). Frames are split by the
FILE of the king's square (a-f vs g-h: the parked arm covers g-h at the start/end of episodes, as in the 2026-11-06 baseline).
Move detection (first vs last frame), exact = source AND target right: (a) known source: target = most-occupied square != source in the last frame AND the source reads empty in the last frame;
(b) no prior: source = square whose p_occ fell most, target = square whose p_occ rose most. Wilson 95% CIs.   python eval_king.py [tag ...]"""
import json
import sys

import numpy as np

SQ = [f"{'abcdefgh'[f]}{r + 1}" for r in range(8) for f in range(8)]
moves = json.load(open("data/kripner_real/meta/moves.json"))["moves"]
old = sorted({r["ep"] for r in json.load(open("results/kripner_king_check/rows_v3.json"))})


def wilson(k, n, z=1.96):
    if n == 0:
        return (0, 0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (100 * (c - h), 100 * (c + h))


def fmt(k, n):
    lo, hi = wilson(k, n)
    return f"{100 * k / max(n, 1):.1f}% ({lo:.0f}-{hi:.0f}) [{k}/{n}]"


def evaluate(d, eps, src):
    rows = []
    for ep in eps:
        mv = moves[str(ep)]
        try:
            a, b = d[f"{ep}_first_{src}"], d[f"{ep}_last_{src}"]
        except KeyError:
            continue
        s, t = SQ.index(mv["source"]), SQ.index(mv["target"])
        p1, p2 = 1 - a[:, 0], 1 - b[:, 0]
        for kind, P, L, ks in (("first", a, p1, s), ("last", b, p2, t)):
            other = np.arange(64) != ks
            fileok = np.arange(64) % 8 <= 5
            probs = P[:, 1:7]
            rows.append({"ep": ep, "kind": kind, "grp": "a-f" if ks % 8 <= 5 else "g-h", "occ": bool(L[ks] > 0.5), "top": bool(L.argmax() == ks), "false_af": int(((L > 0.5) & other & fileok).sum()),
                         "false_all": int(((L > 0.5) & other).sum()), "type_K": bool(probs[ks].argmax() == 5), "white": bool(P[ks, 7] > 0.475)})
        # move detection
        o2 = p2.copy()
        o2[s] = -1
        tgt_a = int(o2.argmax())
        ex_a = tgt_a == t and p2[s] < 0.5
        d_ = p1 - p2
        src_b, tgt_b = int(d_.argmax()), int(d_.argmin())
        rows.append({"ep": ep, "kind": "move", "a_exact": bool(ex_a), "a_target": tgt_a == t, "b_exact": src_b == s and tgt_b == t, "b_source": src_b == s, "b_target": tgt_b == t})
    return rows


def table(rows):
    fr = [r for r in rows if r["kind"] in ("first", "last")]
    mv = [r for r in rows if r["kind"] == "move"]
    out = {}
    for g in ("a-f", "g-h", "all"):
        f = [r for r in fr if g == "all" or r["grp"] == g]
        if not f:
            continue
        out[g] = {"n_frames": len(f), "king_called_occupied": fmt(sum(r["occ"] for r in f), len(f)), "most_occupied_is_king": fmt(sum(r["top"] for r in f), len(f)),
                  "false_occupied_per_frame_af": round(float(np.mean([r["false_af"] for r in f])), 3), "false_occupied_per_frame_all": round(float(np.mean([r["false_all"] for r in f])), 3),
                  "king_type_recall": fmt(sum(r["type_K"] for r in f), len(f)), "king_white": fmt(sum(r["white"] for r in f), len(f))}
    grp = {}
    for r in mv:
        sq_, tq_ = moves[str(r["ep"])]["source"], moves[str(r["ep"])]["target"]
        g = ("src g-h" if sq_[0] in "gh" else "src a-f") + " / " + ("tgt g-h" if tq_[0] in "gh" else "tgt a-f")
        x = grp.setdefault(g, [0, 0, 0])
        x[0] += 1
        x[1] += r["a_exact"]
        x[2] += r["b_exact"]
    out["move_by_region"] = {g: {"n": v[0], "a_known_source": fmt(v[1], v[0]), "b_no_prior": fmt(v[2], v[0])} for g, v in sorted(grp.items())}
    out["move"] = {"n_episodes": len(mv), "a_known_source_exact": fmt(sum(r["a_exact"] for r in mv), len(mv)), "a_target_only": fmt(sum(r["a_target"] for r in mv), len(mv)),
                   "b_no_prior_exact": fmt(sum(r["b_exact"] for r in mv), len(mv)), "b_source_only": fmt(sum(r["b_source"] for r in mv), len(mv)), "b_target_only": fmt(sum(r["b_target"] for r in mv), len(mv))}
    return out


def extras(tags):
    """what the king is called (a-f frames, fixed-camera corners) and false-occupied squares on the mid-episode frames (arm in view)"""
    res = {}
    for tag in tags:
        d = np.load(f"results/pieces/overhead/probs_{tag}.npz")
        names = "PNBRQK"
        types = {c: 0 for c in names + "E"}
        for ep in sorted(int(e) for e in moves if int(e) not in (20, 94)):
            mv = moves[str(ep)]
            for kind, key in (("first", "source"), ("last", "target")):
                P = d[f"{ep}_{kind}_cons"]
                ks = SQ.index(mv[key])
                if ks % 8 <= 5:
                    types["E" if P[ks, 0] >= 0.5 else names[int(P[ks, 1:7].argmax())]] += 1
        mid = [int(((1 - d[f"{ep}_{k}_cons"][:, 0]) > 0.5).sum()) for ep in sorted(int(e) for e in moves if int(e) not in (20, 94)) for k in ("m25", "m50", "m75") if f"{ep}_{k}_cons" in d]
        res[tag] = {"king_called": types, "mid_frames_occupied_squares_mean": float(np.mean(mid)), "mid_frames_n": len(mid)}
    json.dump(res, open("results/pieces/overhead/king_extras.json", "w"), indent=1)
    return res


if __name__ == "__main__":
    tags = sys.argv[1:] or ["base", "t2vit", "multiset"]
    eps_all = sorted(int(e) for e in moves if (int(e) not in (20, 94)))
    res = {}
    for tag in tags:
        d = np.load(f"results/pieces/overhead/probs_{tag}.npz")
        for src in ("median", "frame", "cons"):
            for name, eps in (("all259", eps_all), ("old44", [e for e in old if e in eps_all])):
                res[f"{tag}|{src}|{name}"] = table(evaluate(d, eps, src))
    json.dump(res, open("results/pieces/overhead/king_eval.json", "w"), indent=1)
    print(extras(tags))
    for k, v in res.items():
        m = v["move"]
        af = v.get("a-f", {})
        print(f"{k:28s} a-f: occ {af.get('king_called_occupied', '-')} top {af.get('most_occupied_is_king', '-')} false/frame {af.get('false_occupied_per_frame_af', '-')} | move(a) {m['a_known_source_exact']}  move(b) {m['b_no_prior_exact']}")

