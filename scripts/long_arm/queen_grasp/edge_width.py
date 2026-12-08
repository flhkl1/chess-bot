"""Width vs height from a rectified side view (rectify_piece.py, k px/mm, z = 95 mm at row 0, axis at column 25 k): per row, the outermost
strong horizontal luminance edges within +-15 mm of the axis on each side (smoothed over 3 rows). Writes an overlay and prints JSON
[[z_mm, width_mm, centre_mm], ...]. python edge_width.py RECT.png k OUT.png [min_grad]"""
import json
import sys

import cv2
import numpy as np

path, k, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
gmin = float(sys.argv[4]) if len(sys.argv) > 4 else 6.0
img = cv2.imread(path)
L = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2LAB)[..., 0].astype(float), (0, 0), 1.5)
gx = np.abs(cv2.Sobel(L, cv2.CV_64F, 1, 0, ksize=3)) / 4.0
gx = cv2.blur(gx, (1, 3))
H, W = L.shape
ax = int(round(25 * k))
span = int(15 * k)
ov = img.copy()
res = []
for y in range(0, H, int(k / 2)):
    g = gx[y]
    left = g[ax - span: ax - int(3 * k)]
    right = g[ax + int(3 * k): ax + span]
    li = np.flatnonzero(left > gmin)
    ri = np.flatnonzero(right > gmin)
    if not len(li) or not len(ri):
        continue
    lo = ax - span + li[0]
    hi = ax + int(3 * k) + ri[-1]
    res.append([round(95 - y / k, 1), round((hi - lo) / k, 1), round(((lo + hi) / 2 - ax) / k, 1)])
    cv2.circle(ov, (int(lo), y), 1, (0, 255, 0), -1)
    cv2.circle(ov, (int(hi), y), 1, (255, 0, 255), -1)
cv2.imwrite(out, ov)
print(json.dumps(res))
