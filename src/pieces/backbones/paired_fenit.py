"""Paired CLUSTER bootstrap on Fenit of backbone differences vs a reference: boards fully right and squares right (points).
Fenit photos are game sequences (consecutive photos are near-duplicates), so photos are grouped into clusters = connected components of photos whose labels differ on <= 6 squares,
and the bootstrap resamples whole clusters.   python paired_fenit.py <dir with fenit_all_<m>.json> ref=<m> m1 m2 ... > paired_fenit.json"""
import json
import sys

import numpy as np

d, ref, ms = sys.argv[1], sys.argv[2].split("=")[1], sys.argv[3:]


def load(m):
    r = json.load(open(f"{d}/fenit_all_{m}.json"))
    r.sort(key=lambda x: (x["id"], x["elev"]))
    return np.array([x["y"] for x in r]), np.array([x["pred"] for x in r]), np.array([x["elev"] for x in r])


Y, P, E = load(ref)
R = Y == P
n = len(Y)
par = list(range(n))


def find(i):
    while par[i] != i:
        par[i] = par[par[i]]
        i = par[i]
    return i


for i in range(n):
    for j in range(i + 1, n):
        if (Y[i] != Y[j]).sum() <= 6:
            par[find(i)] = find(j)
cl = {}
for i in range(n):
    cl.setdefault(find(i), []).append(i)
cl = [np.array(v) for v in cl.values()]
rng = np.random.default_rng(0)
B = [np.concatenate([cl[k] for k in rng.integers(0, len(cl), len(cl))]) for _ in range(4000)]
out = {"n_photos": n, "n_clusters": len(cl), "ref": ref}
for m in ms:
    y, p, e = load(m)
    assert (y == Y).all() and np.allclose(e, E), f"photo lists differ for {m}"
    M = y == p
    for tag, sel in (("all", np.arange(n)), ("elev45-60", np.where((E >= 45) & (E < 60))[0])):
        ex = 100 * (M.all(1).astype(float) - R.all(1)); sq = 100 * (M.mean(1) - R.mean(1))
        r = {}
        for nm, v in (("exact_pts", ex), ("squares_pts", sq)):
            bs = [v[b[np.isin(b, sel)]].mean() for b in B]
            r[nm] = [round(float(v[sel].mean()), 2), *[round(float(q), 2) for q in np.percentile(bs, [2.5, 97.5])]]
        out.setdefault(m, {})[tag] = r | {"n": int(len(sel))}
print(json.dumps(out, indent=1))
