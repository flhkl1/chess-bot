"""The nov21 rig frames in runs/ as a small labelled test set (our own cameras, the warm dim light, an almost empty board).

Images: runs/*/overhead.jpg and runs/*/diagonal.jpg (raw frames saved by the relocate / yolo grab scripts on 2026-11-21).
Corners: classical, src/board/detect.py on the undistorted frame, started from the calibrated pose (calib/extrinsics_overhead.json + calib/board_model.json).
Labels: LABELS below. Presence and square were checked by eye on the overhead frame of every run (2026-12-03, gridded contact sheets).
        The piece TYPE is what the run's label.json and docs/NOV21.md say was on the board; it was not re-checked by eye (queen and rook look alike from above).
        label.json itself is NOT ground truth: its `pieces` are what the detector found (it lists one queen twice in 3 runs and misses the queen on f4 in 2).
Left out: 4 runs (white balance test with no clear piece, an unclear frame, two with the arm over the board).
The side camera is mounted on its side; frames are rotated so that the board normal points up, as PieceFinder does.

  items(view) -> the same dicts as canon.test_items, plus "image" (the undistorted, upright BGR frame; there is no file path).
"""
import glob
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src", "board"))
sys.path.insert(0, os.path.join(REPO, "src", "robot"))

Q, P, R = "Q", "P", "R"
D5Q = {"d5": Q}
LABELS = {  # run suffix -> {square: white piece letter}; "?" = a piece is there, type not known
    "141745": D5Q, "151132": D5Q, "151252": D5Q, "151356": D5Q, "151414": D5Q, "151448": D5Q, "151713": D5Q, "152333": D5Q, "153217": D5Q, "153637": D5Q,
    "154734": D5Q, "160120": D5Q, "160410": D5Q, "160602": {"d5": "?"}, "160658": D5Q, "160751": D5Q, "160815": D5Q, "161122": D5Q, "161239": D5Q,
    "161343": D5Q, "161444": D5Q, "161722": {"d5": P}, "162039": {"d5": P}, "163022": {"d5": P}, "165114": {"d5": P, "f4": Q}, "165141": {"d5": P, "f4": Q},
    "165218": {"d5": P, "f4": Q}, "165901": {"h5": P}, "170108": D5Q, "175458": {"d5": P}, "181552": {"d5": P}, "141404": D5Q, "165036": {"d5": P, "f4": Q},
    "165209": {"d5": P, "f4": Q},
}
SKIPPED = ["140053", "163005", "181730", "181748"]


def _rot_pts(p, k, w, h):
    """Points after np.rot90(img, k) (counter-clockwise quarter turns) of a w x h image."""
    p = np.asarray(p, float)
    for _ in range(k % 4):
        p = np.stack([p[:, 1], w - 1 - p[:, 0]], 1)
        w, h = h, w
    return p


def items(view="overhead"):
    import detect as D
    from board_geometry import Camera, load_board_model
    from geometry import h_from_corners

    cam = {c["name"]: Camera.from_dict(c) for c in json.load(open(f"{REPO}/calib/extrinsics_overhead.json"))}[view]
    bm = load_board_model(f"{REPO}/calib/board_model.json")
    X = np.array([bm.corners_mm[n] for n in ("a1", "h1", "h8", "a8")], float)
    c_cal = cam.project(X, distort=False)
    ctr = X.mean(0)
    up = cam.project(np.array([ctr, ctr + 50.0 * np.asarray(bm.normal, float)]), distort=False)
    d = up[1] - up[0]  # image direction of the board normal
    k = (0 if d[1] < 0 else 2) if abs(d[1]) >= abs(d[0]) else (1 if d[0] > 0 else 3)  # quarter turns (counter-clockwise) that make it point up
    out = []
    for f in sorted(glob.glob(f"{REPO}/runs/*/{view}.jpg")):
        run = os.path.basename(os.path.dirname(f))
        lab = LABELS.get(run[-6:])
        if lab is None:
            continue
        im = cv2.undistort(cv2.imread(f), cam.K, cam.dist)
        det = D.detect(im, H_prior=h_from_corners(c_cal))
        if det["corners"] is None or det["score"] < 20:  # 165209 (a hand over half the board) scores 25 and its grid is right
            continue
        h, w = im.shape[:2]
        corners = _rot_pts(det["corners"], k, w, h)
        img = np.ascontiguousarray(np.rot90(im, k))
        y, known = np.zeros(64, int), np.ones(64, bool)
        for sq, t in lab.items():
            s = (int(sq[1]) - 1) * 8 + "abcdefgh".index(sq[0])
            y[s] = "PNBRQK".index(t) + 1 if t != "?" else 5
            known[s] = t != "?"
        out.append({"id": f"{run}/{view}", "path": None, "image": img, "corners": corners, "y": y, "type_known": known, "f": float(cam.K[0, 0]), "src": f"rig_nov21_{view}", "grid_score": int(det["score"])})
    return out


if __name__ == "__main__":
    for v in ("overhead", "diagonal"):
        its = items(v)
        print(v, len(its), "frames;", int(sum((i["y"] > 0).sum() for i in its)), "pieces; image", its[0]["image"].shape if its else None, "grid scores", sorted(i["grid_score"] for i in its)[:5])
        if its:
            it = its[len(its) // 2]
            vis = it["image"].copy()
            cv2.polylines(vis, [it["corners"].astype(np.int32)], True, (0, 255, 0), 2)
            for n, c in zip(("a1", "h1", "h8", "a8"), it["corners"]):
                cv2.putText(vis, n, tuple(c.astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imwrite(os.path.join(os.environ.get("RIG_OUT", "."), f"rig_check_{v}.jpg"), vis)
