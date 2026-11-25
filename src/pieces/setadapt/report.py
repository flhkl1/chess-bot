"""Tables from run_eval.py results.json: per group and method, squares %, pieces right %, exact %, side flips, mode counts, ECE,
and paired cluster-bootstrap 95% CIs of (method - base) (cb-9r03).   python report.py results.json OUT.md [--json OUT.json]"""
import argparse, collections, json
import numpy as np

GROUPS = {
    "T1 Fenit, exact-start support (1 set, 298 boards)": (lambda r: r["tier"] == "T1", "q"),
    "T2 test videos, support within 8 squares of the start": (lambda r: r["tier"] == "T2" and r["dist_from_start"] <= 8, "set_id"),
    "T2 test videos, all (support = closest to the start)": (lambda r: r["tier"] == "T2", "set_id"),
    "T4 Fenit, reference-board support (5 supports)": (lambda r: r["tier"] == "T4" and r["src"] == "fenit", "q"),
    "T4 ChessQ, reference-board support (leave-one-out, per collection)": (lambda r: r["tier"] == "T4" and r["src"] == "chessq", "set_id"),
    "T4 LaCrosse, reference-board support (leave-one-out)": (lambda r: r["tier"] == "T4" and r["src"] == "lacrosse", "q"),
}
NAMES = {"ttt_alone": "head-only TTT (trunk LoRA not run), alone", "ttt_fused": "head-only TTT (trunk LoRA not run), + base",
         "ttt_alone_WRONGSET": "head-only TTT, WRONG-set support, alone", "ttt_fused_WRONGSET": "head-only TTT, WRONG-set support, + base",
         "ttt_fused_WRONGSET2": "head-only TTT, 2nd wrong set, + base", "ttt_fused_WRONGSET3": "head-only TTT, 3rd wrong set, + base"}
ORDER = ["base", "ncc_alone", "ncc_fused", "dino_alone", "dino_fused", "one_alone", "one_fused", "few_alone", "few_fused", "ttt_alone", "ttt_fused", "ttt_alone_WRONGSET", "ttt_fused_WRONGSET", "ttt_fused_WRONGSET2", "ttt_fused_WRONGSET3", "icl_alone", "icl_fused",
         "few_fused_WRONGSET", "icl_alone_SWAPPED", "icl_alone_WRONGSET", "icl_fused_WRONGSET"]
KEYS = ["piece_ok", "occ", "sq", "n", "exact", "one", "flip", "read_empty", "empty_read_piece", "colour_only", "type_only", "both_wrong"]


def sums(rows):
    s = np.zeros(len(KEYS))
    for r in rows:
        s += [r["piece_ok"], r["occ"], r["sq"], r["n"], r["exact"], 1, r["flip"], r["read_empty"], r["empty_read_piece"], r["colour_only"], r["type_only"], r["both_wrong"]]
    return s


def metric(s):
    return {"squares": 100 * s[2] / max(s[3], 1), "pieces": 100 * s[0] / max(s[1], 1), "exact": 100 * s[4] / max(s[5], 1)}


def ece_of(bins):
    b = np.array(bins)
    if b.sum() == 0:
        return float("nan")
    n = b[:, 0].sum()
    return float(sum(abs(b[i, 2] / b[i, 0] - b[i, 1] / b[i, 0]) * b[i, 0] / n for i in range(15) if b[i, 0] > 0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("results"); ap.add_argument("out"); ap.add_argument("--json", default=None); ap.add_argument("--B", type=int, default=2000)
    a = ap.parse_args()
    R = json.load(open(a.results))
    rows = R["rows"]
    rng = np.random.default_rng(0)
    md, out = ["# Set adaptation results (cb-9r03)\n", "Numbers are on boards NOT used for any choice. `alone` = the method only; `fused` = log-linear with the base reader (weight fixed on the tune videos). CI = paired cluster bootstrap 95% of (method - base).\n"], {}
    for gname, (sel, cl) in GROUPS.items():
        g = [r for r in rows if sel(r)]
        if not g:
            continue
        by = collections.defaultdict(dict)
        for r in g:
            by[r["method"]][(r["ep"], r["q"])] = r
        base = by["base"]
        keys = sorted(base)
        clusters = sorted({(base[k][cl] if cl in ("set_id",) else k[1]) for k in keys})
        cidx = {c: [i for i, k in enumerate(keys) if (base[k][cl] if cl == "set_id" else k[1]) == c] for c in clusters}
        nb, ns = len(keys), len({base[k]["set_id"] for k in keys})
        md.append(f"\n## {gname}\n{nb} (support, query) pairs, {ns} set(s), mean coverage of query pieces by the support classes {100 * np.mean([base[k]['coverage'] for k in keys]):.0f}%\n")
        md.append("| method | squares % | pieces right % | exact boards % | flips | type-only | colour-only | read-empty | empty-read-piece | ECE | d pieces (CI) | d exact (CI) |\n|---|---|---|---|---|---|---|---|---|---|---|---|")
        out[gname] = {}
        per_base = np.array([sums([base[k]]) for k in keys])
        for m in ORDER:
            if m not in by or not all(k in by[m] for k in keys):
                continue
            per_m = np.array([sums([by[m][k]]) for k in keys])
            s = per_m.sum(0)
            mt = metric(s)
            dp, de = [], []
            for _ in range(a.B):
                pick = rng.integers(len(clusters), size=len(clusters))
                ids = np.concatenate([cidx[clusters[p]] for p in pick])
                sm, sb = per_m[ids].sum(0), per_base[ids].sum(0)
                dp.append(metric(sm)["pieces"] - metric(sb)["pieces"]); de.append(metric(sm)["exact"] - metric(sb)["exact"])
            ci = lambda v: f"{np.mean(v):+.1f} [{np.percentile(v, 2.5):+.1f}, {np.percentile(v, 97.5):+.1f}]"
            bins = np.zeros((15, 3))
            tiers = {r["tier"] for r in g}
            for t in tiers:
                bins += np.array(R["ece_bins"].get(f"{t}|{m}", np.zeros((15, 3))))
            e = ece_of(bins)
            md.append(f"| {NAMES.get(m, m)} | {mt['squares']:.1f} | {mt['pieces']:.1f} | {mt['exact']:.1f} | {int(s[6])} | {int(s[10])} | {int(s[9])} | {int(s[7])} | {int(s[8])} | {e:.3f} | {'-' if m == 'base' else ci(dp)} | {'-' if m == 'base' else ci(de)} |")
            out[gname][m] = {**mt, "flips": int(s[6]), "ece": e, "d_pieces": None if m == "base" else [float(np.mean(dp)), float(np.percentile(dp, 2.5)), float(np.percentile(dp, 97.5))],
                             "d_exact": None if m == "base" else [float(np.mean(de)), float(np.percentile(de, 2.5)), float(np.percentile(de, 97.5))]}
    open(a.out, "w").write("\n".join(md) + "\n")
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)
    print("\n".join(md))


if __name__ == "__main__":
    main()
