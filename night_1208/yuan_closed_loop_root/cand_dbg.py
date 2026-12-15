"""Why was a look refused? Every candidate labelling of the frame's lattice with its score parts and its square-colour score.
cand_dbg.py CLOSED_LOOP_DIR LOOP_LOG.json TAG FRAME [OUT.jpg]"""
import json
import sys

sys.path.insert(0, sys.argv[1])
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import perceive as P  # noqa: E402
from perceive import Perception, project, ray_plane  # noqa: E402
from real.cameras import Undistort  # noqa: E402

K = np.asarray(Undistort("calib/camera_intrinsics_wrist.json").newK, float)
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", K, 0.042, dev="cpu", yolo_base="yolo11s-pose.yaml", colour_sign=1.0)
rec = [r for r in json.load(open(sys.argv[2])) if r["tag"] == sys.argv[3]][0]
pred = np.array(rec["T_cam_pred"], float)
img = cv2.imread(sys.argv[4])
half, det, lat = per.corners(img)
print(f"{sys.argv[3]}: {len(det)} corners detected, lattice ok {lat.get('ok')} n {lat.get('n')}")
ij, pts = np.asarray(lat["ij"], float), np.asarray(lat["pts"], float)
sq = ray_plane(pred, per.Kh, pts)[0] / per.s
rows = []
for M in P.SYM2:
    u = ij @ M.T
    o0 = np.round(np.median(sq - u, axis=0))
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            X = u + o0 + [dx, dy]
            keep = (np.abs(X) <= 3).all(1)
            if keep.sum() < 6:
                continue
            obj = per.board_xyz(X[keep])
            T, _ = per._pnp(obj, pts[keep])
            if T is None or not np.isfinite(T).all() or T[2, 3] <= 0:
                continue
            rp, _ = project(T, per.Kh, obj)
            rms = float(np.sqrt(np.mean(np.sum((rp - pts[keep]) ** 2, 1))))
            dp = float(np.linalg.norm(T[:3, 3] - pred[:3, 3])) * 1000
            c = np.clip((np.trace(T[:3, :3].T @ pred[:3, :3]) - 1) / 2, -1, 1)
            da = float(np.degrees(np.arccos(c)))
            col, ncol = per.square_colours(img, T)
            rows.append((dp + 3 * da + 6 * float((~keep).sum()), dp, da, int(keep.sum()), int((~keep).sum()), rms, col, ncol, T, X, keep))
rows.sort(key=lambda r: r[0])
for r in rows[:7]:
    print(f"  score {r[0]:6.1f} = {r[1]:5.1f} mm + 3 x {r[2]:4.1f} deg + 6 x {r[4]} off-board; {r[3]} corners kept, rms {r[5]:.2f} px{' (over 2.0: dropped)' if r[5] > 2.0 else ''}; "
          f"colours {r[6]:+.2f} over {r[7]}; camera {np.round(r[8][:3, 3] * 1000, 1).tolist()}; X range {r[9].min(0).astype(int).tolist()}..{r[9].max(0).astype(int).tolist()}")
print("  predicted camera:", np.round(pred[:3, 3] * 1000, 1).tolist())
if len(sys.argv) > 5:
    v = half.copy()
    best = [r for r in rows if r[6] > 0][0] if any(r[6] > 0 for r in rows) else rows[0]
    for (x, y), X, k in zip(pts, best[9], best[10]):
        cv2.circle(v, (int(x), int(y)), 4, (0, 220, 0) if k else (0, 0, 255), 2)
        cv2.putText(v, f"{int(X[0])},{int(X[1])}", (int(x) + 5, int(y) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 0, 255), 1)
    for d in det:
        cv2.circle(v, (int(d[0]), int(d[1])), 2, (255, 255, 0), -1)
    cv2.imwrite(sys.argv[5], cv2.resize(v, None, fx=2, fy=2), [cv2.IMWRITE_JPEG_QUALITY, 80])
