"""The robot's view: board grid + every piece PiecePose sees (base point, top point, type), drawn on photos or on a video.

  python overlay.py --weights W.pt --out DIR IMAGE_OR_VIDEO [...]        corners from the classical detector (src/board/detect.py), tracked from frame to frame in a video
  python overlay.py --weights W.pt --out DIR --set chessred_val --n 6    labelled local sets (corners from the manifest)

read(model, img, corners) is the per-frame reader other code can call: canonical crop -> PiecePose -> one piece per square (base point decides the square).
"""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canon as C  # noqa: E402

Y = C.Y
LETTERS = "PNBRQKpnbrqk"
VIDEO = (".mp4", ".mov", ".avi", ".mkv")


def read(model, img, corners, f=None, imgsz=800, conf=0.25, device=None, margin=C.MARGIN, off=False):
    """One frame -> list of pieces {square 0..63, name 'a1', cls 0..11, conf, base (x,y) px, top (x,y) px, offset (dx,dy) squares from the square centre}.
    off=True also returns the pieces whose base point lies outside the 64 squares (square None, name 'off', board = base point in board coordinates);
    give a larger margin (e.g. 0.5) to look further around the board."""
    H, W = img.shape[:2]
    cam = Y.camera(np.asarray(corners, float), W, H, f)
    x0, y0, x1, y1 = C.canon_box(cam, W, H, margin)
    r = model.predict(img[y0:y1, x0:x1], imgsz=imgsz, conf=conf, iou=0.6, verbose=False, max_det=150, device=device)[0]
    if r.keypoints is None or len(r.boxes) == 0:
        return []
    kp = r.keypoints.xy.cpu().numpy() + [x0, y0]
    cls, cf = r.boxes.cls.cpu().numpy().astype(int), r.boxes.conf.cpu().numpy()
    B = C.to_board(C.img_to_board(corners), kp[:, 0])
    out, taken = [], set()
    for i in np.argsort(-cf):
        X, Yb = B[i]
        if not (0 <= X < 8 and 0 <= Yb < 8):
            if off:
                out.append({"square": None, "name": "off", "cls": int(cls[i]), "conf": float(cf[i]), "base": kp[i, 0], "top": kp[i, 1], "board": (float(X), float(Yb))})
            continue
        s = int(Yb) * 8 + int(X)
        if s in taken:
            continue
        taken.add(s)
        out.append({"square": s, "name": "abcdefgh"[s % 8] + str(s // 8 + 1), "cls": int(cls[i]), "conf": float(cf[i]), "base": kp[i, 0], "top": kp[i, 1], "offset": (float(X - int(X) - 0.5), float(Yb - int(Yb) - 0.5))})
    return out


def draw(img, corners, pieces, scale=None):
    """Grid in thin lines; each piece as its axis (base dot -> top dot) and its letter. White pieces in cyan, black pieces in orange."""
    v = img.copy()
    s = scale or max(1.0, max(v.shape[:2]) / 900.0)
    t = max(1, int(round(s)))
    Hbi = np.linalg.inv(C.img_to_board(corners))
    for i in range(9):
        for a, b in (((i, 0), (i, 8)), ((0, i), (8, i))):
            p = C.to_board(Hbi, np.array([a, b], float)).astype(int)
            cv2.line(v, tuple(p[0]), tuple(p[1]), (90, 220, 90), t, cv2.LINE_AA)
    for pc in pieces:
        col = (255, 230, 80) if pc["cls"] < 6 else (40, 140, 255)
        b, tp = tuple(np.round(pc["base"]).astype(int)), tuple(np.round(pc["top"]).astype(int))
        cv2.line(v, b, tp, col, 2 * t, cv2.LINE_AA)
        cv2.circle(v, b, int(4 * s), col, -1, cv2.LINE_AA)
        cv2.circle(v, tp, int(3 * s), (255, 255, 255), -1, cv2.LINE_AA)
        org = (tp[0] + int(5 * s), tp[1] - int(4 * s))
        cv2.putText(v, LETTERS[pc["cls"]], org, cv2.FONT_HERSHEY_SIMPLEX, 0.7 * s, (0, 0, 0), 4 * t, cv2.LINE_AA)
        cv2.putText(v, LETTERS[pc["cls"]], org, cv2.FONT_HERSHEY_SIMPLEX, 0.7 * s, col, 2 * t, cv2.LINE_AA)
    return v


def find_corners(img, prior=None):
    """Classical: track from the last corners, else search the whole frame. Returns (corners or None, method)."""
    sys.path.insert(0, os.path.join(C.REPO, "src", "board"))
    import detect as D
    from geometry import h_from_corners

    d = D.detect(img, H_prior=None if prior is None else h_from_corners(prior))
    return (d["corners"] if d["ok"] else None), d["method"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="*")
    ap.add_argument("--weights", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--set", default=None)
    ap.add_argument("--n", type=int, default=6)
    ap.add_argument("--imgsz", type=int, default=800)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--device", default=None)
    ap.add_argument("--every", type=int, default=1, help="video: use every k-th frame")
    a = ap.parse_args()
    from ultralytics import YOLO

    model = YOLO(a.weights)
    os.makedirs(a.out, exist_ok=True)
    if a.set:
        items = C.test_items(a.set)
        for it in [items[i] for i in np.linspace(0, len(items) - 1, a.n).astype(int)]:
            img = cv2.imread(it["path"])
            pcs = read(model, img, it["corners"], it.get("f"), a.imgsz, a.conf, a.device)
            name = os.path.splitext(os.path.basename(it["path"]))[0]
            cv2.imwrite(f"{a.out}/{a.set}_{name}.jpg", draw(img, it["corners"], pcs))
            print(a.set, name, len(pcs), "pieces")
    for path in a.inputs:
        name = os.path.splitext(os.path.basename(path))[0]
        if path.lower().endswith(VIDEO):
            cap = cv2.VideoCapture(path)
            fps, wr, prior, k, lost = cap.get(cv2.CAP_PROP_FPS) or 30.0, None, None, 0, 0
            while True:
                ok, img = cap.read()
                if not ok:
                    break
                k += 1
                if (k - 1) % a.every:
                    continue
                c, _ = find_corners(img, prior)
                prior = c if c is not None else prior
                lost += c is None
                v = draw(img, c, read(model, img, c, None, a.imgsz, a.conf, a.device)) if c is not None else img
                if wr is None:
                    wr = cv2.VideoWriter(f"{a.out}/{name}_view.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps / a.every, (v.shape[1], v.shape[0]))
                wr.write(v)
            if wr is not None:
                wr.release()
            print(path, k, "frames, board not found in", lost)
        else:
            img = cv2.imread(path)
            c, how = find_corners(img)
            if c is None:
                print(path, "board not found")
                continue
            pcs = read(model, img, c, None, a.imgsz, a.conf, a.device)
            cv2.imwrite(f"{a.out}/{name}_view.jpg", draw(img, c, pcs))
            print(path, how, len(pcs), "pieces:", " ".join(LETTERS[p["cls"]] + p["name"] for p in sorted(pcs, key=lambda p: p["square"])))
