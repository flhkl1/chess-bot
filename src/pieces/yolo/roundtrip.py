"""Decoder round-trip: feed the GROUND-TRUTH rule boxes (clipped to the image) through decode() and require y back. Also checks the camera sign
(the top of the cylinder is nearer the camera than its base) on every board. Run from the data checkout:  python roundtrip.py [set ...]
Writes results/pieces/yolo/roundtrip.json."""
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ycommon import OUT, board_boxes, camera, clip_box, decode, load_chessred, load_fenit, load_video_items, project


def check(items, name, limit=None):
    rng = np.random.default_rng(0)
    if limit and len(items) > limit:
        items = [items[i] for i in rng.choice(len(items), limit, replace=False)]
    wrong_sq, n_sq, exact, bad_up, nbox = 0, 0, 0, 0, 0
    worst = []
    for it in items:
        if it.get("W") is None:
            im = cv2.imread(it["path"])
            it["H"], it["W"] = im.shape[:2]
        W, H = it["W"], it["H"]
        cam = camera(it["corners"], W, H, it.get("f"))
        up = project(cam, np.array([[4.0, 4.0, 0.0], [4.0, 4.0, 1.5]]))[1]
        bad_up += int(up[1] >= up[0])
        bx = board_boxes(cam, it["y"])
        boxes = np.array([clip_box(b, W, H)[0] for _, _, b in bx]).reshape(-1, 4)
        cls = np.array([c - 1 for _, c, _ in bx])
        pred, _ = decode(cam, (W, H), boxes, cls, np.ones(len(bx)))
        w = int((pred != it["y"]).sum())
        wrong_sq += w
        n_sq += 64
        exact += w == 0
        nbox += len(bx)
        worst.append((w, it["id"]))
    worst.sort(reverse=True)
    r = {"n_boards": len(items), "n_boxes": nbox, "squares_recovered_pct": 100 * (1 - wrong_sq / n_sq), "exact_boards_pct": 100 * exact / len(items), "camera_sign_bad": bad_up, "worst": worst[:5]}
    print(name, json.dumps(r), flush=True)
    return r


if __name__ == "__main__":
    sets = {"video_train": lambda: load_video_items("items_cls_train_sam"), "video_val": lambda: load_video_items("items_cls_val"), "video_test": lambda: load_video_items("items_test"),
            "chessred_train": lambda: load_chessred("train"), "chessred_test": lambda: load_chessred("test"), "fenit": load_fenit}
    res = {}
    for k in sys.argv[1:] or sets:
        res[k] = check(sets[k](), k, limit=3000 if k == "video_train" else None)
    os.makedirs(OUT, exist_ok=True)
    json.dump(res, open(f"{OUT}/roundtrip.json", "w"), indent=1)
