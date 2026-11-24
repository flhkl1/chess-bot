"""Same split and counts as far_rank_confusion.py (baseline), for the 13-class head: side flips vs type errors, near vs far half.
  python far_rank_confusion13.py out/name13 [T json from calibrate]  -> prints and writes <base>.farrank.json"""
import json, os, sys
import cv2, numpy as np
BASE = sys.argv[1]
Z = np.load(BASE + ".npz"); meta = json.load(open(BASE + ".meta.json"))
items = {x["id"]: x for x in json.load(open(os.path.expanduser("~/.cache/claude-scratch/percep-model/out/items_all.json")))}
N = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
res = {}
for mode, key in (("GT corners", "logits"), ("BoardNet corners", "det_logits")):
    pred = Z[key].argmax(-1); Y = np.array([m["y"] for m in meta])
    valid = ~np.isnan(Z[key]).any((1, 2))
    far = np.zeros_like(Y, bool)
    for i, m in enumerate(meta):
        c = np.array(items[m["id"]]["corners"])
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), np.float32(c))
        p = cv2.perspectiveTransform(np.float32([[[(k % 8) + .5, (k // 8) + .5] for k in range(64)]]), H)[0]
        far[i] = p[:, 1] < np.median(p[:, 1])
    out = {}
    for name, sel in (("near", ~far), ("far", far)):
        sel = sel & valid[:, None]
        occ = (Y > 0) & sel
        wrong = (pred != Y) & occ
        both = wrong & (pred > 0)
        tY, tP = np.where(Y <= 6, Y, Y - 6), np.where(pred <= 6, pred, pred - 6)
        side = both & (tY == tP); typ = both & (tY != tP)
        top = {}
        for t in range(1, 13):
            m_ = (Y == t) & sel & (pred != t)
            for pc, cnt in zip(*np.unique(pred[m_], return_counts=True)):
                top[f"{N[t]}>{N[pc]}"] = int(cnt)
        out[name] = {"occupied": int(occ.sum()), "err_%": round(100 * wrong.sum() / occ.sum(), 2), "side_flips": int(side.sum()), "type_errs": int(typ.sum()),
                     "occupied_read_empty": int((wrong & (pred == 0)).sum()), "top": dict(sorted(top.items(), key=lambda x: -x[1])[:8])}
    res[mode] = out
    print(mode, json.dumps(out))
json.dump(res, open(BASE + ".farrank.json", "w"), indent=1)
