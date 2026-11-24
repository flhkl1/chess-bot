"""13-class head vs old 2-means head, same boards (paired). Per source: n, exact boards, side flips, type errors, per-square error, and a paired
bootstrap CI (over boards) of the exact-board difference, plus discordant counts (13-class right & old wrong / old right & 13-class wrong).
  python compare_heads.py eval13_dump base_dump out.json [calib.json]"""
import json, sys
import numpy as np
import baseline_report as br
import calibrate as C
n13, old, outp = sys.argv[1:4]
T, b = 1.0, np.zeros(13)
if len(sys.argv) > 4:
    c = json.load(open(sys.argv[4]))["T_plus_class_bias"]; T, b = c["T"], np.array(c["bias"])
Z13 = np.load(n13 + ".npz"); M13 = json.load(open(n13 + ".meta.json"))
Zo = dict(np.load(old + ".npz")); Mo = json.load(open(old + ".meta.json"))
assert [m["id"] for m in M13] == [m["id"] for m in Mo]
Y = np.array([m["y"] for m in M13]); src = np.array([m["src"] for m in M13])
Zo["_y"] = Y
P13 = {"GT": Z13["logits"].argmax(-1)}
Po = {"GT": br.decode_all(Zo, "", "lum")}
def kinds(pred, y):
    both = (pred != y) & (y > 0) & (pred > 0)
    tY, tP = np.where(y <= 6, y, y - 6), np.where(pred <= 6, pred, pred - 6)
    return int((both & (tY == tP)).sum()), int((both & (tY != tP)).sum())
rng = np.random.default_rng(0)
out = {}
for s in sorted(set(src)):
    m = src == s
    a, o, y = P13["GT"][m], Po["GT"][m], Y[m]
    ea, eo = (a == y).all(1), (o == y).all(1)
    d = ea.astype(float) - eo.astype(float)
    bs = [d[rng.integers(0, len(d), len(d))].mean() for _ in range(2000)]
    f13, t13 = kinds(a, y); fo, to = kinds(o, y)
    out[s] = {"n": int(m.sum()), "exact_13class": float(ea.mean()), "exact_old2means": float(eo.mean()), "diff_exact": float(d.mean()), "diff_ci95": [float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))],
              "only13_right": int((ea & ~eo).sum()), "only_old_right": int((~ea & eo).sum()),
              "sq_err_13class": float((a != y).mean()), "sq_err_old": float((o != y).mean()),
              "flips_13class": f13, "type_13class": t13, "flips_old": fo, "type_old": to}
    r = out[s]
    print(f"{s:20s} n={r['n']:4d} exact 13c {r['exact_13class']:.3f} old {r['exact_old2means']:.3f} diff {r['diff_exact']:+.3f} CI[{r['diff_ci95'][0]:+.3f},{r['diff_ci95'][1]:+.3f}] discordant 13c-only {r['only13_right']} old-only {r['only_old_right']} | flips 13c {f13} old {fo} | type 13c {t13} old {to}")
json.dump(out, open(outp, "w"), indent=1)
