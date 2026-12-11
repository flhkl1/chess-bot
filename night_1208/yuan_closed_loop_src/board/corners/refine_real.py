"""Re-fit the corner labels of a real-photo source whose board corners were not clicked on the 8x8 block (chessred2k: its four
corners are the paper board's outer edge, white margin included, so inner corners from them are off by ~9 px, 0.2 of a square).

  python refine_real.py IN_ITEMS OUT_ITEMS --src chessred2k

Per item of that source: H from the 49 labelled inner corners (data.prep_real keeps them in lattice order); each projected corner snaps
to the nearest classical X-corner candidate (lattice.xcorners, sub-pixel) within 0.35 of the local square, H is re-fitted with RANSAC on
those pairs (piece-covered corners excluded), twice, the second time within 0.2 of a square. Then: a corner with a candidate within
max(2.5 px, 0.08 square) of the final projection is visible AT the candidate; a piece-covered one stays ignored (at the projection);
any other one (no candidate: blur, glare, a hand) is ignored. Items with fewer than 12 RANSAC inliers or a fit worse than 1.5 px rms are
dropped. The board quad is mapped with the new H as well. Items of other sources are copied unchanged.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import lattice as LT  # noqa: E402

IJ = np.array([[i, j] for i in range(1, 8) for j in range(1, 8)], np.float64)


def sides(H, ij):
    p = cv2.perspectiveTransform(ij.reshape(-1, 1, 2), H).reshape(-1, 2)
    s = np.min([np.linalg.norm(cv2.perspectiveTransform((ij + e).reshape(-1, 1, 2), H).reshape(-1, 2) - p, axis=1)
                for e in (np.array([1.0, 0.0]), np.array([0.0, 1.0]))], 0)
    return p, s


def snap(p, cand, rad):
    d = np.linalg.norm(cand[None, :, :] - p[:, None, :], axis=2)
    j = d.argmin(1)
    ok = d[np.arange(len(p)), j] <= rad
    return cand[j], ok


def refine(it):
    allp = np.asarray(it["all"], float)
    ignset = {tuple(np.round(q, 3)) for q in np.asarray(it["ign"], float).reshape(-1, 2)}
    piece = np.array([tuple(np.round(q, 3)) in ignset for q in allp])
    H, _ = cv2.findHomography(IJ, allp)
    img = cv2.imread(it["img"])
    cand, _, _ = LT.xcorners(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    if len(cand) < 12:
        return None, "few candidates"
    for frac in (0.35, 0.2):
        p, s = sides(H, IJ)
        q, ok = snap(p, cand, frac * s)
        use = ok & ~piece
        if use.sum() < 12:
            return None, "few snapped"
        H2, inl = cv2.findHomography(IJ[use], q[use], cv2.RANSAC, 2.0)
        if H2 is None or inl.sum() < 12:
            return None, "no fit"
        H = H2
    p, s = sides(H, IJ)
    q, ok = snap(p, cand, np.maximum(2.5, 0.08 * s))
    vis = ok & ~piece
    rms = float(np.sqrt(np.mean(np.sum((p[vis] - q[vis]) ** 2, 1)))) if vis.any() else 99
    if vis.sum() < 12 or rms > 1.5:
        return None, "bad fit"
    pos = q[vis]
    ign = p[~vis]
    allnew = np.where(vis[:, None], q, p)
    out = dict(it, pos=pos.round(3).tolist(), ign=ign.round(3).tolist(), all=allnew.round(3).tolist(), refined={"rms": round(rms, 3), "visible": int(vis.sum())})
    if it.get("quad"):
        Q = np.asarray(it["quad"], float).reshape(-1, 1, 2)
        bq = cv2.perspectiveTransform(Q, np.linalg.inv(cv2.findHomography(IJ, allp)[0]))
        out["quad"] = cv2.perspectiveTransform(np.round(bq), H).reshape(-1, 2).round(3).tolist()
        out["quad_clicked"] = it["quad"]
    return out, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inp")
    ap.add_argument("out")
    ap.add_argument("--src", default="chessred2k")
    a = ap.parse_args()
    items = [json.loads(l) for l in open(a.inp)]
    res, why, n = [], {}, 0
    for it in items:
        if it["src"] != a.src:
            res.append(it)
            continue
        n += 1
        r, w = refine(it)
        if r is None:
            why[w] = why.get(w, 0) + 1
        else:
            res.append(r)
    with open(a.out, "w") as f:
        for it in res:
            f.write(json.dumps(it) + "\n")
    print(json.dumps({"src": a.src, "items": n, "kept": n - sum(why.values()), "dropped": why}))


if __name__ == "__main__":
    main()
