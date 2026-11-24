"""Measure the folding board's hinge gap: find the 49 inner X-corners individually (findChessboardCornersSB, not a
homography) in both fixed cameras, label them (file, rank) from the uniform-grid fit, triangulate, then look at the
spacing between successive rank lines and file lines in 3D. A gap g at the hinge shows as the two spacings around it
being longer by about g/2 each.
usage: python hinge_gap.py OUTDIR"""
import json, sys
from pathlib import Path
import cv2, numpy as np

IK = Path.home() / "Desktop/chess/chess-bot-ik-real"
sys.path.insert(0, str(IK / "src/robot"))
from board_geometry import Camera  # noqa: E402

out = Path(sys.argv[1])
cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(IK / "calib/extrinsics_overhead.json"))}
bm = json.load(open(IK / "calib/board_model.json"))
C = {k: np.array(v) for k, v in bm["corners_mm"].items()}
a1, fd, rd = C["a1"], (C["h1"] - C["a1"]) / 8, (C["a8"] - C["a1"]) / 8
inner = np.array([a1 + f * fd + r * rd for r in range(1, 8) for f in range(1, 8)])     # uniform model, (f, r) order
lab = [(f, r) for r in range(1, 8) for f in range(1, 8)]
found, P = {}, {}
for name in ("overhead", "diagonal"):
    c = cams[name]
    und = cv2.undistort(cv2.imread(str(out / f"{name}.jpg")), c.K, c.dist)
    g = cv2.cvtColor(und, cv2.COLOR_BGR2GRAY)
    uc = Camera(name, c.K, np.zeros(5), c.T_rc)
    pred = uc.project(inner, distort=False)
    sq_px = np.median(np.linalg.norm(np.diff(pred.reshape(7, 7, 2), axis=1), axis=2))
    w = max(3, int(sq_px * 0.3))
    pts = cv2.cornerSubPix(g, pred.astype(np.float32).reshape(-1, 1, 2).copy(), (w, w), (-1, -1),
                           (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01)).reshape(-1, 2)
    print(f"{name}: square ~{sq_px:.0f} px, saddle-point window {w} px")
    D = np.linalg.norm(pred[:, None] - pts[None], axis=2)
    idx = D.argmin(1)
    if len(set(idx)) != 49:
        sys.exit(f"{name}: ambiguous labelling")
    found[name] = pts[idx]
    print(f"{name}: 49 inner corners, distance to the uniform-grid prediction median {np.median(D[range(49), idx]):.2f} px")
    T_cr = np.linalg.inv(c.T_rc)
    P[name] = c.K @ T_cr[:3, :]
X = cv2.triangulatePoints(P["overhead"], P["diagonal"], found["overhead"].T, found["diagonal"].T)
X = (X[:3] / X[3]).T.reshape(7, 7, 3)            # [rank line 1..7][file line 1..7]
fdir = fd / np.linalg.norm(fd); rdir = rd / np.linalg.norm(rd)
rank_pos = np.array([(X[i] - a1) @ rdir for i in range(7)]).mean(1)    # mean position of each rank line along rdir
file_pos = np.array([(X[:, j] - a1) @ fdir for j in range(7)]).mean(1)
print("rank-line spacings (mm), lines 1|2 .. 7|8:", np.round(np.diff(rank_pos), 2).tolist())
print("file-line spacings (mm), lines a|b .. g|h:", np.round(np.diff(file_pos), 2).tolist())
fs = np.diff(file_pos).mean()
rs = np.diff(rank_pos)
s_r = np.r_[rs[:2], rs[4:]].mean()                # spacings away from the hinge line (line 4 = between ranks 4 and 5)
gap = (rs[2] + rs[3]) - 2 * s_r
print(f"square along files {fs:.2f} mm, along ranks away from the hinge {s_r:.2f} mm, hinge gap ~ {gap:.2f} mm")
json.dump({"square_files_mm": float(fs), "square_ranks_mm": float(s_r), "hinge_gap_mm": float(gap),
           "rank_line_pos_mm": rank_pos.tolist(), "file_line_pos_mm": file_pos.tolist()}, open(out / "hinge.json", "w"), indent=1)
