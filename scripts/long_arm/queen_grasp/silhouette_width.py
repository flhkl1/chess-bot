"""Width vs height of a piece from a rectified side view (rectify_piece.py output, k px per mm, z = 95 mm at row 0, axis at t = 0 = column 25 k):
per row, the piece is the run around the axis whose colour stays within `tol` (Lab) of the piece's own colour at that height (median of the
central +-2 mm), stopped at the first strong change. Writes an overlay. python silhouette_width.py RECT.png k OUT.png [tol] [axis_shift_mm]"""
import json
import sys

import cv2
import numpy as np

path, k, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
tol = float(sys.argv[4]) if len(sys.argv) > 4 else 14.0
sh = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
img = cv2.imread(path)
lab = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 1.2), cv2.COLOR_BGR2LAB).astype(float)
H, W = lab.shape[:2]
ax = int(round((25 + sh) * k))
res = []
ov = img.copy()
for y in range(0, H, max(1, int(k / 2))):
    z = 95 - y / k
    row = lab[y]
    ref = np.median(row[ax - int(2 * k): ax + int(2 * k) + 1], 0)
    d = np.linalg.norm(row - ref, axis=1)
    lo = ax
    while lo > 0 and d[lo - 1] < tol:
        lo -= 1
    hi = ax
    while hi < W - 1 and d[hi + 1] < tol:
        hi += 1
    w = (hi - lo + 1) / k
    res.append((round(z, 1), round(w, 1), round((lo + hi) / 2 / k - 25, 1)))
    cv2.circle(ov, (lo, y), 1, (0, 255, 0), -1)
    cv2.circle(ov, (hi, y), 1, (0, 255, 0), -1)
cv2.imwrite(out, ov)
print(json.dumps(res))
