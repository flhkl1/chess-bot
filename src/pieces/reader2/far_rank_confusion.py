"""Per-class confusion split by distance from the camera: near ranks vs far ranks of the picture. 'Far' = the half of the board
farther from the camera (the canvas top edge, via the corner geometry), computed per image from the GT corners."""
import json, os, sys, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import baseline_report as br
base = sys.argv[1]
Z = dict(np.load(base + ".npz")); meta = json.load(open(base + ".meta.json")); Z["_y"] = np.array([m["y"] for m in meta])
items = {x["id"]: x for x in json.load(open(os.path.expanduser("~/.cache/claude-scratch/percep-model/out/items_all.json")))}
pred = br.decode_all(Z, "", "lum"); Y = Z["_y"]
N = br.NAMES
far = np.zeros_like(Y, bool)
for i, m in enumerate(meta):
    c = np.array(items[m["id"]]["corners"]); a1, h1, h8, a8 = c
    # board-plane y (rank axis) at each square centre -> image y via homography; far = smaller image y than the board's centre line
    import cv2
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), np.float32(c))
    ctr = np.array([[[(k % 8) + .5, (k // 8) + .5] for k in range(64)]], np.float32)
    p = cv2.perspectiveTransform(ctr, H)[0]
    far[i] = p[:, 1] < np.median(p[:, 1])
out = {}
for name, sel in (("near", ~far), ("far", far)):
    occ = (Y > 0) & sel
    err = ((pred != Y) & occ).sum(); n = occ.sum()
    rec = {N[c]: [int(((Y == c) & sel).sum()), round(100 * float(((pred == c) & (Y == c) & sel).sum() / max(((Y == c) & sel).sum(), 1)), 1)] for c in range(1, 13)}
    top = {}
    for t in range(1, 13):
        m = (Y == t) & sel & (pred != t)
        for pcl, cnt in zip(*np.unique(pred[m], return_counts=True)):
            top[f"{N[t]}>{N[pcl]}"] = int(cnt)
    out[name] = {"occupied_squares": int(n), "err_%": round(100 * float(err / n), 2), "recall[n,%]": rec, "top_confusions": dict(sorted(top.items(), key=lambda x: -x[1])[:10])}
json.dump(out, open(base + ".farrank.json", "w"), indent=1)
for k, v in out.items():
    print(k, v["occupied_squares"], "err%", v["err_%"], v["top_confusions"])
    print("  recall", v["recall[n,%]"])
