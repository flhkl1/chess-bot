"""What PiecePose reads on our own rig photos, as contact sheets.

  python rig_show.py --weights W.pt --out DIR [--session DIR] [--n 9] [--views overhead,diagonal]

nov21_<view>.jpg: the nov21 rig frames whose pieces were checked by eye (rig_nov21.py). Green = piece read right, red = read wrong
    (the letter read, then the true one), red ring = a labelled piece that was not found, red letter on an empty square = a false piece.
session_<camera>.jpg: frames of a recording session (DIR/<camera>/*.jpg, no labels). The board is found by src/board/lattice.py, which
    does not decide where a1 is, so only the grid and the pieces are drawn: cyan = read as the light side, orange = the dark side.
Every tile is the canonical crop the model sees, with the grid, each piece's axis (base dot to top dot) and its letter (upper case = light side).
Grey = a piece the model places next to the board (base point outside the 64 squares).
"""
import argparse
import glob
import importlib.util
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import canon as C  # noqa: E402

_spec = importlib.util.spec_from_file_location("canon_overlay", os.path.join(HERE, "overlay.py"))  # by path: src/pieces/yolo has an overlay.py too
O = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(O)

Y = C.Y
TW, TH = 620, 520
GREEN, RED = (60, 200, 60), (40, 40, 235)


def put(v, text, org, col, s=0.6, t=2):
    cv2.putText(v, text, org, cv2.FONT_HERSHEY_SIMPLEX, s, (0, 0, 0), t + 2, cv2.LINE_AA)
    cv2.putText(v, text, org, cv2.FONT_HERSHEY_SIMPLEX, s, col, t, cv2.LINE_AA)


def tile(img, corners, pieces, y=None, known=None, f=None, caption=""):
    H, W = img.shape[:2]
    cam = Y.camera(np.asarray(corners, float), W, H, f)
    x0, y0, x1, y1 = C.canon_box(cam, W, H)
    k = min(TW / (x1 - x0), (TH - 26) / (y1 - y0))
    v = cv2.resize(img[y0:y1, x0:x1], None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC if k > 1 else cv2.INTER_AREA)
    to = lambda p: tuple(int(round(a)) for a in ((np.asarray(p, float) - [x0, y0]) * k))  # noqa: E731
    Hbi = np.linalg.inv(C.img_to_board(corners))
    for i in range(9):
        for a, b in (((i, 0), (i, 8)), ((0, i), (8, i))):
            p = C.to_board(Hbi, np.array([a, b], float))
            cv2.line(v, to(p[0]), to(p[1]), (150, 230, 150), 1, cv2.LINE_AA)
    right = wrong = 0
    seen = set()
    for pc in pieces:
        letter = O.LETTERS[pc["cls"]]
        if pc["square"] is None:  # next to the board: no label to compare with
            col, text = (200, 200, 200), letter
        elif y is None:
            col, text = ((255, 230, 80) if pc["cls"] < 6 else (40, 140, 255)), letter
        else:
            seen.add(pc["square"])
            true = int(y[pc["square"]])
            ok = true > 0 and (pc["cls"] + 1 == true or not known[pc["square"]])
            col = GREEN if ok else RED
            text = letter if ok else (letter + " is " + Y.NAMES[true] if true > 0 else letter + " (none)")
            right, wrong = right + ok, wrong + (not ok)
        b, tp = to(pc["base"]), to(pc["top"])
        cv2.line(v, b, tp, col, 2, cv2.LINE_AA)
        cv2.circle(v, b, 5, col, -1, cv2.LINE_AA)
        cv2.circle(v, tp, 3, (255, 255, 255), -1, cv2.LINE_AA)
        put(v, text, (tp[0] + 6, tp[1] - 5), col)
    missed = 0
    if y is not None:
        for s in np.flatnonzero(np.asarray(y) > 0):
            if int(s) not in seen:
                c = C.to_board(Hbi, np.array([[s % 8 + 0.5, s // 8 + 0.5]], float))[0]
                cv2.circle(v, to(c), 14, RED, 2, cv2.LINE_AA)
                put(v, "missed " + Y.NAMES[int(y[s])], (to(c)[0] + 16, to(c)[1] + 5), RED)
                missed += 1
    out = np.full((TH, TW, 3), 255, np.uint8)
    out[26:26 + v.shape[0], :v.shape[1]] = v[:TH - 26, :TW]
    if y is not None:
        caption += f"   {right} right, {wrong} wrong, {missed} missed"
    cv2.putText(out, caption, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 60, 60), 1, cv2.LINE_AA)
    return out, (right, wrong, missed)


def sheet(tiles, cols=3):
    rows = (len(tiles) + cols - 1) // cols
    s = np.full((rows * TH, cols * TW, 3), 255, np.uint8)
    for i, t in enumerate(tiles):
        s[(i // cols) * TH:(i // cols + 1) * TH, (i % cols) * TW:(i % cols + 1) * TW] = t
    return s


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--session", default=None)
    ap.add_argument("--n", type=int, default=9)
    ap.add_argument("--views", default="overhead,diagonal")
    ap.add_argument("--cams", default="overhead")
    ap.add_argument("--rot", type=int, default=0, help="quarter turns (counter-clockwise) applied to the session frames")
    ap.add_argument("--imgsz", type=int, default=800)
    a = ap.parse_args()
    from ultralytics import YOLO

    model = YOLO(a.weights)
    os.makedirs(a.out, exist_ok=True)
    if a.views:
        import rig_nov21 as RG

        for view in a.views.split(","):
            items = RG.items(view)
            order = sorted(range(len(items)), key=lambda i: (-int((items[i]["y"] > 0).sum()), i))
            pick = order[: a.n // 2] + [i for i in np.linspace(0, len(items) - 1, a.n).astype(int).tolist() if i not in order[: a.n // 2]]
            tiles, tot = [], np.zeros(3, int)
            for i, it in enumerate(items):
                pcs = O.read(model, it["image"], it["corners"], it["f"], a.imgsz, off=True)
                t, st = tile(it["image"], it["corners"], pcs, it["y"], it["type_known"], it["f"], f"nov21 {view}  run {it['id'].split('/')[0][-6:]}")
                tot += st
                if i in pick[: a.n]:
                    tiles.append(t)
            cv2.imwrite(f"{a.out}/nov21_{view}.jpg", sheet(tiles), [cv2.IMWRITE_JPEG_QUALITY, 90])
            print(f"nov21 {view}: {len(items)} frames, pieces right {tot[0]}, wrong {tot[1]}, missed {tot[2]}; sheet shows {len(tiles)}")
    if a.session:
        sys.path.insert(0, os.path.join(C.REPO, "src", "board"))
        import lattice as L

        for cam in a.cams.split(","):
            files = sorted(glob.glob(f"{a.session}/{cam}/*.jpg"))
            tiles, found = [], 0
            for fp in [files[i] for i in np.linspace(0, len(files) - 1, min(len(files), 3 * a.n)).astype(int)]:
                img = np.ascontiguousarray(np.rot90(cv2.imread(fp), a.rot))
                d = L.find(img)
                if not d["ok"]:
                    continue
                found += 1
                if len(tiles) < a.n:
                    pcs = O.read(model, img, d["corners"], None, a.imgsz, off=True)
                    tiles.append(tile(img, d["corners"], pcs, caption=f"{os.path.basename(a.session)} {cam}  frame {os.path.basename(fp)[:-4]}   {len(pcs)} pieces read")[0])
            if tiles:
                cv2.imwrite(f"{a.out}/session_{cam}.jpg", sheet(tiles), [cv2.IMWRITE_JPEG_QUALITY, 90])
            print(f"session {cam}: board found in {found} of the frames tried; sheet shows {len(tiles)}")
