# ruff: noqa: SIM115
"""Step 1 (tripo venv): write generated views of ~10 TRAINING photos to data/pieces/real/views/ (gitignored; derived from ChessReD,
never committed) with their projected labels.  data/pieces/tripo/venv/bin/python src/pieces/real/gen_views.py"""

import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]
from depth_views import depth_view
from views import ANG, apply_h, h_from_corners, homography_view, new_view_params

sys.path[:0] = [os.path.join(HERE, "..", "..", "data"), os.path.join(HERE, "..", "..", "board")]
from chessred import ChessReD

VIEWS = [("elev", 20, "elev+20"), ("elev_abs", 80, "elev80"), ("elev", -15, "elev-15"), ("az", 45, "az+45"), ("az", -45, "az-45"), ("az", 90, "az+90"), ("az", -90, "az-90")]
ds = ChessReD("data/chessred")
train = sorted(i for i in ds.split_ids("chessred2k/train") if i in ds.corners)
by_e = sorted(train, key=lambda i: ANG[i]["elev"])
ids = [by_e[int(q * (len(by_e) - 1))] for q in np.linspace(0.03, 0.97, 10)]
OUT = "data/pieces/real/views"
os.makedirs(OUT, exist_ok=True)
meta = []
for iid in ids:
    img = cv2.imread(f"data/pieces/real/img1536/{iid}.jpg")
    c = np.asarray(ds.oriented_corners(iid)) * 0.5
    cache = {}
    for kind, delta, name in VIEWS:
        e, az, d = new_view_params(iid, kind, delta)
        v, _, grid, _ = homography_view(img, c, iid, e, az, d)
        cv2.imwrite(f"{OUT}/{iid}_{name}_homography.jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 93])
        meta.append({"iid": iid, "view": name, "method": "homography", "elev": e, "az": az, "grid": grid.tolist(), "hole": None})
        v2, grid2, hole = depth_view(img, c, iid, e, az, d, cache)
        cv2.imwrite(f"{OUT}/{iid}_{name}_depth.jpg", v2, [cv2.IMWRITE_JPEG_QUALITY, 93])
        meta.append({"iid": iid, "view": name, "method": "depth", "elev": e, "az": az, "grid": grid2.tolist(), "hole": hole})
json.dump(meta, open(f"{OUT}/meta.json", "w"))
print(len(meta), "views of", ids)
