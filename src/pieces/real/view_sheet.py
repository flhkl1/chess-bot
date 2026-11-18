# ruff: noqa: SIM115
"""Contact sheet of generated views of TRAINING photos with the projected grid and the FEN letters overlaid."""

import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..")]
from data_real import RealIndex
from views import homography_view, new_view_params

LETTERS = "?PNBRQKpnbrqk"
VIEWS = [("elev", 20, "elev+20"), ("elev_abs", 80, "elev 80"), ("elev", -15, "elev-15"), ("az", 45, "az+45"), ("az", -45, "az-45"), ("az", 90, "az+90"), ("az", -90, "az-90")]


def overlay(view, grid, y, label):
    v = view.copy()
    for i in range(9):
        cv2.polylines(v, [np.round(grid[i]).astype(np.int32)], False, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.polylines(v, [np.round(grid[:, i]).astype(np.int32)], False, (0, 0, 255), 2, cv2.LINE_AA)
    for sq in range(64):
        r, f = divmod(sq, 8)
        if y[sq]:
            p = (grid[r, f] + grid[r + 1, f + 1]) / 2
            cv2.putText(v, LETTERS[y[sq]], (int(p[0]) - 8, int(p[1]) + 8), 0, 0.7, (0, 255, 0) if y[sq] <= 6 else (255, 255, 0), 2)
    cv2.putText(v, label, (10, 40), 0, 1.2, (255, 255, 255), 4)
    cv2.putText(v, label, (10, 40), 0, 1.2, (0, 0, 0), 2)
    return v


def main(out, ids, method="homography", depth_fn=None):
    idx = RealIndex()
    rows = []
    for iid in ids:
        img = cv2.imread(f"data/pieces/real/img1536/{iid}.jpg")
        c = idx.corners[iid]
        tiles = [overlay(img, __import__("views").apply_h(__import__("views").h_from_corners(c), __import__("views").LATTICE).reshape(9, 9, 2), idx.labels[iid], f"source {iid} e{idx.ang[iid]['elev']:.0f} a{idx.ang[iid]['az']:.0f}")]
        for kind, delta, name in VIEWS:
            e, az, d = new_view_params(iid, kind, delta)
            if method == "homography":
                v, _, grid, _ = homography_view(img, c, iid, e, az, d)
            else:
                v, grid = depth_fn(img, c, iid, e, az, d)
            tiles.append(overlay(v, grid, idx.labels[iid], name))
        tiles = [cv2.resize(t, (480, 480)) for t in tiles]
        rows.append(np.hstack(tiles))
    cv2.imwrite(out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])


if __name__ == "__main__":
    idx = RealIndex()
    tr = idx.split("train")
    ids = tr[::144][:6]
    os.makedirs("results/pieces/real/views", exist_ok=True)
    main("results/pieces/real/views/sheet_homography.jpg", ids)
    print(ids)
