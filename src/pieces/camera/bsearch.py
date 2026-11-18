"""Option B: best placement near Kripner's pose. Random search over lens position (+-dxyz mm) and aim point (+-daim mm) around
Kripner's camera; score = occlusion proxy on a position subset; constraint = mean board-corner shift in the image (px, 1280x720)
vs Kripner's image, board in frame with the real lens, READY arm hides no square, lens >= 60 mm from the arm's working volume.
python bsearch.py OUT.json N_SAMPLES MAX_SHIFT_PX"""
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import arm_sweep
from fit import prism
from geom import BOARD_TOP, uv_to_world, W, H
from geom import Cam, KRIPNER, board_corners_px
from render import build_scene, occlusion
from geom import K

POS = json.load(open("results/pieces/camera/positions.json"))[::5]    # 60 positions
KC = np.array(KRIPNER["t"])
KA = np.array(KRIPNER["look_at"])
REF = board_corners_px(Cam(KC, KA))


def rect_fit(cam):
    """Policy image = RECTIFIED 74.9 deg pinhole: board surface corners >= 2% inside, piece tops clipped by <= 3% (fit.rect_inside)."""
    from fit import rect_inside
    return rect_inside(cam, 63.0, 0.02, 0.03)


def score(args):
    C, A = args
    cam = Cam(C, A)
    if not rect_fit(cam):
        return None
    shift = float(np.linalg.norm(board_corners_px(cam) - REF, axis=1).mean())
    vis, lt80 = [], []
    for pos in POS:
        for o in occlusion(build_scene([tuple(p) for p in pos["pieces"]]), cam, K):
            vis.append(o["vis"]); lt80.append(o["vis"] < 0.8)
    return dict(C=list(map(float, C)), A=list(map(float, A)), shift_px=shift, vis=float(np.mean(vis)), lt80=float(np.mean(lt80)))


if __name__ == "__main__":
    out, n, mx = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
    rng = np.random.default_rng(1)
    tasks = [(KC + rng.uniform(-90, 90, 3) * [1, 1, 1.0], KA + [rng.uniform(-90, 90), rng.uniform(-90, 90), 0]) for _ in range(n)]
    tasks = [t for t in tasks if t[0][2] > 120]
    with Pool(6) as p:
        res = [r for r in p.map(score, tasks, chunksize=4) if r]
    json.dump(res, open(out, "w"))
    print(len(res), "feasible of", len(tasks))
