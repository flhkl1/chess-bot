# ruff: noqa
# Run from the repo root: python src/pieces/real/angles_chessred.py results/pieces/real/chessred2k_angles.json
"""Camera angle of every ChessReD2K photo from its 4 labelled board corners.
Model: pinhole, square pixels, principal point at the image centre, unknown focal f (solved per image from the
homography's orthonormality constraints; median per phone model when the view is too close to top-down to solve).
Outputs elevation (90 = straight down), azimuth (0 = behind White, 90 = from h-file side...), distance in board widths."""
import json, sys
import numpy as np
sys.path[:0] = ["src/data", "src/board"]
from chessred import ChessReD  # noqa: E402
from geometry import h_from_corners  # noqa: E402

ds = ChessReD("data/chessred")
d = json.load(open("data/chessred/annotations.json"))
imgs = {im["id"]: im for im in d["images"]}
split = {i: s for s in ("train", "val", "test") for i in d["splits"]["chessred2k"][s]["image_ids"]}
rows = []
for iid in sorted(ds.corners):
    im = imgs[iid]
    c = np.asarray(ds.oriented_corners(iid), float)  # a1,h1,h8,a8 in px
    c = c - [im["width"] / 2, im["height"] / 2]
    H = h_from_corners(c)  # board units (0..8) -> centred px
    H = H / np.linalg.norm(H[:, 0])
    h1, h2 = H[:, 0], H[:, 1]
    f2 = []
    den = h1[2] * h2[2]
    if abs(den) > 1e-12:
        f2.append(-(h1[0] * h2[0] + h1[1] * h2[1]) / den)
    den = h1[2] ** 2 - h2[2] ** 2
    if abs(den) > 1e-12:
        f2.append(-(h1[0] ** 2 + h1[1] ** 2 - h2[0] ** 2 - h2[1] ** 2) / den)
    f2 = [x for x in f2 if x > 0]
    rows.append(dict(iid=iid, cam=im["camera"], split=split.get(iid), c=c, H=H, f=np.sqrt(np.median(f2)) if f2 else np.nan))
# focal: per image if plausible, else per-camera median
fmed = {}
for cam in {r["cam"] for r in rows}:
    fs = [r["f"] for r in rows if r["cam"] == cam and np.isfinite(r["f"]) and 1000 < r["f"] < 8000]
    fmed[cam] = float(np.median(fs))
out = []
for r in rows:
    f = r["f"] if np.isfinite(r["f"]) and 0.7 * fmed[r["cam"]] < r["f"] < 1.4 * fmed[r["cam"]] else fmed[r["cam"]]
    Kinv = np.diag([1 / f, 1 / f, 1])
    M = Kinv @ r["H"]
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    r3 = np.cross(r1, r2)
    R = np.c_[r1, r2, r3]
    cam_pos = -R.T @ t  # camera centre in board coords (squares), board plane z=0
    rel = cam_pos - [4, 4, 0]
    horiz = np.hypot(rel[0], rel[1])
    elev = np.degrees(np.arctan2(abs(rel[2]), horiz))
    az = np.degrees(np.arctan2(rel[0], -rel[1])) % 360  # 0 = camera behind White (rank-1 side), 90 = h-file side
    dist = np.linalg.norm(rel) / 8
    out.append(dict(iid=int(r["iid"]), split=r["split"], cam=r["cam"], f=float(f), elev=float(elev), az=float(az), dist=float(dist)))
json.dump(out, open(sys.argv[1], "w"), indent=0)
E = np.array([o["elev"] for o in out]); A = np.array([o["az"] for o in out]); D = np.array([o["dist"] for o in out])
print("focal medians", {k: round(v) for k, v in fmed.items()})
print("elevation deg: pct 0/5/25/50/75/95/100:", np.percentile(E, [0, 5, 25, 50, 75, 95, 100]).round(1))
print("elevation histogram (10-deg bins from 0):", np.histogram(E, bins=range(0, 100, 10))[0])
print("azimuth histogram (45-deg bins from 0):", np.histogram(A, bins=range(0, 405, 45))[0])
print("distance (board widths): pct 5/50/95:", np.percentile(D, [5, 50, 95]).round(2))
for s in ("train", "val", "test"):
    e = np.array([o["elev"] for o in out if o["split"] == s]); a = np.array([o["az"] for o in out if o["split"] == s])
    print(s, len(e), "elev median %.0f, range %.0f-%.0f" % (np.median(e), e.min(), e.max()), "az hist", np.histogram(a, bins=range(0, 405, 45))[0])
