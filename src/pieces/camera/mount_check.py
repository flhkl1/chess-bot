"""Clearance of the recommended diagonal-camera stand: vertical pole + horizontal boom, pole set back `b` mm from the lens
(away from the board centre). Env as complement.py (BOARD_CELL, BOARD_NEAR, ARM=extended).
python mount_check.py COMP.json OUT.json"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).parent))
import armgeom
from geom import BOARD_CY

if __name__ == "__main__":
    o = json.load(open(sys.argv[1]))
    P, n, nb = armgeom.swept_points(keep=0.35)
    tree = cKDTree(P)
    ok = {k: v for k, v in o["diag"].items() if v["lens_clear"] >= 60}
    top = sorted(ok.items(), key=lambda kv: -kv[1]["J"])[:4]
    res = {}
    for k, v in top:
        x, y, z = v["lens"]
        away = np.array([x, y - BOARD_CY]); away = away / np.linalg.norm(away)
        rows = {}
        for b in (0, 40, 80, 120, 160, 200):
            px, py = np.array([x, y]) + b * away
            pole = np.c_[np.full(41, px), np.full(41, py), np.linspace(0, z, 41)]
            t = np.linspace(0, 1, 21)[:, None]
            boom = np.c_[px + t[:, 0] * (x - px), py + t[:, 0] * (y - py), np.full(21, z)]
            rows[b] = dict(pole_base=[float(px), float(py)], pole=float(tree.query(pole)[0].min()), boom=float(tree.query(boom)[0].min()), lens=float(tree.query([[x, y, z]])[0][0]))
        res[k] = dict(lens=v["lens"], J=v["J"], by_setback=rows)
        print(k, {b: (round(r["pole"]), round(r["boom"])) for b, r in rows.items()})
    json.dump(res, open(sys.argv[2], "w"), indent=1)
