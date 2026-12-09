"""A rectified side view of a piece from ONE calibrated overhead frame: the image is sampled on the vertical plane through the
square's centre that faces the camera (lateral t in mm across the line of sight, height z in mm over the board top), so a piece's
silhouette reads directly as width vs height (at its own depth; parts off the plane shift by < 1 mm for a 20 mm piece at ~600 mm).
python rectify_piece.py FRAME EXTRINSICS OUT_PREFIX SQUARES [px_per_mm]"""
import json
import sys

import cv2
import numpy as np

frame, ext, pre, sqs = sys.argv[1:5]
k = float(sys.argv[5]) if len(sys.argv) > 5 else 8.0
bm = json.load(open("calib/board_model_long.json"))
cam = [c for c in json.load(open(ext)) if c["name"] == "overhead"][0]
K, Tcr = np.array(cam["K"]), np.array(cam["T_rc"])       # T_rc: the camera pose in the robot frame
T = np.linalg.inv(Tcr)
C = Tcr[:3, 3]
o, fd, rd = (np.array(bm[x], float) for x in ("origin_mm", "files_dir", "ranks_dir"))
S, ztop = bm["square_mm"], bm["top_surface_z_mm"]
img = cv2.imread(frame)


def proj(X):
    Xc = X @ T[:3, :3].T + T[:3, 3]
    uv = Xc @ K.T
    return uv[..., :2] / uv[..., 2:3]


for sq in sqs.split(","):
    f, r = "abcdefgh".index(sq[0]), int(sq[1]) - 1
    c = o + (f + 0.5) * S * fd + (r + 0.5) * S * rd
    c[2] = ztop
    v = c - C
    v[2] = 0
    v /= np.linalg.norm(v)
    u = np.array([-v[1], v[0], 0.0])                          # horizontal, across the line of sight
    ts = np.arange(-25, 25, 1 / k)
    zs = np.arange(95, -3, -1 / k)
    X = c[None, None, :] + ts[None, :, None] * u[None, None, :] + zs[:, None, None] * np.array([0, 0, 1.0])[None, None, :]
    uv = proj(X).astype(np.float32)
    out = cv2.remap(img, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR)
    for zz in range(0, 95, 5):                                  # a tick every 5 mm, longer every 10
        y = int(round((95 - zz) * k))
        cv2.line(out, (0, y), (int(k * (3 if zz % 10 else 6)), y), (0, 255, 0), 1)
        if zz % 10 == 0:
            cv2.putText(out, str(zz), (int(k * 6.5), y + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1)
    for tt in (-10, 0, 10):
        x = int(round((tt + 25) * k))
        cv2.line(out, (x, 0), (x, out.shape[0] - 1), (255, 0, 0) if tt else (0, 0, 255), 1)
    cv2.imwrite(f"{pre}_{sq}.png", out)
    print(sq, "centre", np.round(c, 1).tolist(), "range to camera", round(float(np.linalg.norm(c - C)), 1), "mm, elevation", round(float(np.degrees(np.arctan2(C[2] - c[2], np.linalg.norm((C - c)[:2])))), 1), "deg")
