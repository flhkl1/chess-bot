"""Score the chesscog-style fine-tune arm (cb-nza0) from chesscog_arm.py outputs: tables with paired bootstrap CIs, plus a failure gallery.
  python arm_score.py --arm DIR --feat FEATDIR --ep EPDIR --params params.json --items items_eval.json --out OUTPREFIX
Posteriors (design.md addendum): ft = calibrated softmax of the fine-tuned logits (base calibration reused); ft+base = log p_ft + log p_base;
ft+few = log p_ft + log p_few (few-shot prototype posterior of #290, tau from params.json 'few alone', weight 1). No tuning here."""
import argparse, collections, glob, json, os, sys
import cv2, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import methods as M
import run_eval as RE

LAB = ".PNBRQKpnbrqk"
NAMES = ["base", "few_fused_290", "ft", "ft+base", "ft+few", "ft_noshear", "ft_WRONGSET", "ft_SWAPPED_vs_true", "ft_SWAPPED_vs_swappedtruth"]
KEYS = ["piece_ok", "occ", "sq", "n", "exact", "flip", "colour_only", "type_only"]


def lg(*ps):
    return M.softmax(sum(np.log(p + 1e-9) for p in ps))


def stats(p, y):
    m = y >= 0
    return M.board_stats(p.argmax(1)[m], y[m])


def main():
    ap = argparse.ArgumentParser()
    for k in ("arm", "feat", "ep", "params", "items", "out"):
        ap.add_argument("--" + k, required=True)
    ap.add_argument("--B", type=int, default=5000)
    a = ap.parse_args()
    P = json.load(open(a.params))
    F = M.Feats(f"{a.feat}/eval")
    eps = {e["name"]: e for e in json.load(open(f"{a.ep}/episodes_eval.json"))}
    rows, probs = [], {}
    for f in sorted(glob.glob(f"{a.arm}/*.npz")):
        name = os.path.basename(f)[:-4]
        r = np.load(f)
        ep = eps[name]
        E = RE.Episode(F, ep, None)
        for i, q in enumerate(r["qids"].tolist()):
            y = np.array(r["y"][i])
            pb = M.calibrated(r["logits_base"][i])
            assert np.allclose(pb.argmax(1), F.base_probs(q).argmax(1)), "base read differs from extract.py features"
            raw = E.query(F, q, [])
            pf, pres = M.sims_to_probs(raw["few"], P["few"]["alone"]["tau"])
            pfew = M.with_fallback(pf, pres, pb)
            ff = P["few"]["fused"]
            pfused = RE.decode("few", raw["few"], ff["tau"], ff["w"], pb, E.present)
            pft = M.calibrated(r["logits_main"][i])
            psw = M.calibrated(r["logits_swap"][i])
            o = {"base": pb, "few_fused_290": pfused, "ft": pft, "ft+base": lg(pft, pb), "ft+few": lg(pft, pfew), "ft_noshear": M.calibrated(r["logits_noshear"][i]),
                 "ft_WRONGSET": M.calibrated(r["logits_wrong"][i]), "ft_SWAPPED_vs_true": psw}
            for k, p in list(o.items()) + [("ft_SWAPPED_vs_swappedtruth", psw)]:
                yy = np.where(y < 0, y, M.swap_colour(y)) if k.endswith("swappedtruth") else y
                s = stats(p, yy)
                s.update(ep=name, tier=ep["tier"], set_id=ep["set_id"], q=q, method=k)
                rows.append(s)
            probs[(name, q)] = {k: v for k, v in o.items() if k in ("base", "ft", "ft+base", "ft+few", "few_fused_290")}
    rng = np.random.default_rng(0)
    md = ["# chesscog-style fine-tune arm (cb-nza0): results\n",
          "Pre-registered in docs/setadapt/design.md (addendum 2026-11-28). Support = ONE start-position photo per set (benchmarks have one; chesscog used two). Queries: fixed subsets (Fenit 100 boards, up to 40 per video). One fit seed. Software: timm 1.0.31 (scratch pip install), base reader train13_B_full. One unreadable Fenit image excluded before the subset draw (design.md amendment). CI = paired bootstrap 95% of (method - base), clustered by board (T1) or set (T2).\n"]
    out = {}
    for tier, title, cl in (("T1", "T1 Fenit, exact-start support (1 set)", "q"), ("T2", "T2 test videos, support within 8 squares of start (12 sets)", "set_id")):
        g = [r for r in rows if r["tier"] == tier]
        if not g:
            continue
        ncl = len({r["q"] for r in g if r["method"] == "base"})
        md += [f"\n## {title}\n", f"{ncl} query boards.\n", "| method | squares err % | pieces right % | exact boards % | flips | colour-only | type-only | d pieces right (CI) | d sq err (CI) | d exact (CI) |", "|---|---|---|---|---|---|---|---|---|---|"]
        by = collections.defaultdict(dict)
        for r in g:
            by[r["method"]][(r["ep"], r["q"])] = r
        base = by["base"]
        keys = list(base)
        clusters = collections.defaultdict(list)
        for k in keys:
            clusters[k[1] if cl == "q" else eps[k[0]]["set_id"]].append(k)
        cl_list = list(clusters.values())
        def agg(m, ks):
            s = np.array([[by[m][k][c] for c in ("piece_ok", "occ", "sq", "n", "exact")] for k in ks if k in by[m]], float).sum(0)
            return 100 * s[0] / max(s[1], 1), 100 * (1 - s[2] / max(s[3], 1)), 100 * s[4] / max(len(ks), 1)
        idx = [rng.integers(len(cl_list), size=len(cl_list)) for _ in range(a.B)]
        for m in NAMES:
            if m not in by:
                continue
            ks = [k for k in keys if k in by[m]]
            p, e, x = agg(m, ks)
            sm = {c: int(sum(by[m][k][c] for k in ks)) for c in ("flip", "colour_only", "type_only")}
            ci = ["-", "-", "-"]
            if m not in ("base",) and not m.endswith("swappedtruth"):
                d = np.array([[a_ - b_ for a_, b_ in zip(agg(m, sum((cl_list[j] for j in ix), [])), agg("base", sum((cl_list[j] for j in ix), [])))] for ix in idx[:1000]])
                lo, hi = np.percentile(d, [2.5, 97.5], axis=0)
                pb_, eb, xb = agg("base", keys)
                pt = (p - pb_, e - eb, x - xb)
                ci = [f"{pt[i]:+.2f} [{lo[i]:+.2f}, {hi[i]:+.2f}]" for i in range(3)]
            md.append(f"| {m} | {e:.2f} | {p:.1f} | {x:.1f} | {sm['flip']} | {sm['colour_only']} | {sm['type_only']} | {ci[0]} | {ci[1]} | {ci[2]} |")
            out[f"{tier}|{m}"] = {"sq_err": e, "pieces": p, "exact": x, "ci": ci}
    open(a.out + ".md", "w").write("\n".join(md) + "\n")
    json.dump({"summary": out, "rows": rows}, open(a.out + ".json", "w"))
    print("\n".join(md))
    gallery(rows, probs, a)


def gallery(rows, probs, a):
    """Per method (base, ft, ft+few): the 4 worst boards (most wrong squares), every wrong square drawn with TRUE>PRED; plus top confusion pairs (text)."""
    sys.path.insert(0, os.path.join(HERE, ".."))
    from data import MARG_TOP, MARG_X, S, canvas_perm, canonical_quad
    import chesscog_arm as C
    items = {i["id"]: i for i in json.load(open(a.items))}
    rows_by = {(r["method"], r["ep"], r["q"]): r for r in rows}
    ys = {}
    for f in glob.glob(f"{a.arm}/*.npz"):
        r = np.load(f)
        for i, q in enumerate(r["qids"].tolist()):
            ys[(os.path.basename(f)[:-4], q)] = np.array(r["y"][i])
    methods = ["base", "ft", "ft+few"]
    rowimgs, lines = [], []
    for m in methods:
        worst = sorted(probs, key=lambda k: -(ys[k] >= 0).sum() + (probs[k][m].argmax(1)[ys[k] >= 0] == ys[k][ys[k] >= 0]).sum())[:4]
        tiles = []
        conf = collections.Counter()
        for k in probs:
            y, pr = ys[k], probs[k][m].argmax(1)
            for t, p in zip(y, pr):
                if t >= 0 and t != p:
                    conf[(LAB[t], LAB[p])] += 1
        lines.append(f"{m}: top confusions true>pred " + ", ".join(f"{t}>{p} x{n}" for (t, p), n in conf.most_common(8)))
        for k in worst:
            im, c, K = C.load_item(items[k[1]])
            q, i = canonical_quad(c)
            from data import warp_canvas
            cv = warp_canvas(im, q).copy()
            perm = canvas_perm(i)
            y, pr = ys[k], probs[k][m].argmax(1)
            nw = 0
            for cell in range(64):
                sq = perm[cell]
                rc, cc = divmod(cell, 8)
                x0, y0 = int((MARG_X + cc) * S), int((MARG_TOP + rc) * S)
                if y[sq] >= 0 and y[sq] != pr[sq]:
                    nw += 1
                    cv2.rectangle(cv, (x0, y0), (x0 + S, y0 + S), (0, 0, 255), 2)
                    cv2.putText(cv, f"{LAB[y[sq]]}>{LAB[pr[sq]]}", (x0 + 2, y0 + S - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(cv, f"{m} {k[0][-11:]} wrong {nw}", (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
            tiles.append(cv)
        rowimgs.append(np.hstack(tiles))
    img = np.vstack(rowimgs)
    pad = np.zeros((26 * len(lines) + 8, img.shape[1], 3), np.uint8)
    for n, l in enumerate(lines):
        cv2.putText(pad, l[:230], (6, 22 + 26 * n), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(a.out + "_failure_gallery.jpg", np.vstack([pad, img]), [cv2.IMWRITE_JPEG_QUALITY, 85])
    print("gallery", a.out + "_failure_gallery.jpg")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
