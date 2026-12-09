"""Draw the board grid and the vertical axes (0-70 mm, ticks every 10 mm) over chosen squares on an overhead frame, with the rig's
calibrated overhead camera (extrinsics_long.json T_rc) and board model.  python overhead_axes.py FRAME EXTRINSICS OUT [squares]"""
import json
import sys

import cv2
import numpy as np

frame, ext, out = sys.argv[1:4]
sqs = (sys.argv[4] if len(sys.argv) > 4 else "d1,e1,d8,e8").split(",")
bm = json.load(open("calib/board_model_long.json"))
cam = [c for c in json.load(open(ext)) if c["name"] == "overhead"][0]
K, T = np.array(cam["K"]), np.linalg.inv(np.array(cam["T_rc"]))      # T_rc: the camera pose in the robot frame
o, fd, rd, top = (np.array(bm[k], float) for k in ("origin_mm", "files_dir", "ranks_dir", "center_mm"))
S = bm["square_mm"]
ztop = bm["top_surface_z_mm"]


def P(X):
    X = np.atleast_2d(X)
    Xc = (T[:3, :3] @ X.T).T + T[:3, 3]
    uv = (K @ Xc.T).T
    return uv[:, :2] / uv[:, 2:3]


def centre(sq):
    f, r = "abcdefgh".index(sq[0]), int(sq[1]) - 1
    c = o + (f + 0.5) * S * fd + (r + 0.5) * S * rd
    c[2] = ztop
    return c


img = cv2.imread(frame)
for i in range(9):
    for a, b in ((o + i * S * fd, o + i * S * fd + 8 * S * rd), (o + i * S * rd, o + i * S * rd + 8 * S * fd)):
        a, b = a.copy(), b.copy()
        a[2] = b[2] = ztop
        p = P(np.array([a, b])).astype(int)
        cv2.line(img, tuple(p[0]), tuple(p[1]), (0, 255, 0), 1)
for sq in sqs:
    c = centre(sq)
    pts = P(np.array([c + [0, 0, z] for z in range(0, 71, 10)])).astype(int)
    cv2.line(img, tuple(pts[0]), tuple(pts[-1]), (0, 0, 255), 1)
    for z, p in zip(range(0, 71, 10), pts):
        cv2.circle(img, tuple(p), 2, (255, 0, 0), -1)
        if z % 20 == 0:
            cv2.putText(img, str(z), tuple(p + [4, 0]), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 0), 1)
    cv2.putText(img, sq, tuple(pts[0] + [-10, 12]), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
    print(sq, "base px", pts[0].tolist(), "px per 10 mm up", np.round(np.linalg.norm(np.diff(pts, axis=0), axis=1), 1).tolist())
cv2.imwrite(out, img)
