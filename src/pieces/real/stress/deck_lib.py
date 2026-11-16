"""Helpers for the feh deck (results/pieces/real/stress/feh/): slides are 1920x1080 PNGs named <n>-<nn>_<what>.png with captions/<same name>.txt. Derived images
(contain ChessReD / ChessQ / Fenit photos) are gitignored."""
import os

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = "results/pieces/real/stress/feh"
LET = {i + 1: c for i, c in enumerate("PNBRQKpnbrqk")}
plt.rcParams.update({"font.size": 15, "axes.spines.top": False, "axes.spines.right": False, "figure.facecolor": "white"})
GOOD, BAD, GREY, BLUE, ORANGE = "#2a9d8f", "#d1495b", "#8d99ae", "#3b6ea5", "#e08e2b"


def slide(name, fig, caption):
    os.makedirs(f"{OUT}/captions", exist_ok=True)
    fig.savefig(f"{OUT}/{name}.png", dpi=100)
    plt.close(fig)
    open(f"{OUT}/captions/{name}.txt", "w").write(caption.strip() + "\n")
    print("slide", name)


def new(title, w=19.2, h=10.8):
    fig = plt.figure(figsize=(w, h))
    fig.text(0.02, 0.965, title, fontsize=26 if len(title) < 60 else 20, weight="bold", va="top")
    return fig


def draw_preds(img, corners, y, pred, scale=640):
    """Overlay grid + per-square prediction letters (green right / red wrong; small grey letter = the label when wrong). corners a1,h1,h8,a8 in px; y,pred: 64 ints r*8+f."""
    im = img.copy()
    s = scale / max(im.shape[:2])
    im = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    c = np.asarray(corners, np.float32) * s
    H = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), c)
    pr = lambda x, yy: cv2.perspectiveTransform(np.array([[[x, yy]]], np.float32), H)[0, 0]  # noqa: E731
    for t in range(9):
        cv2.line(im, tuple(int(v) for v in pr(t, 0)), tuple(int(v) for v in pr(t, 8)), (255, 255, 0), 1)
        cv2.line(im, tuple(int(v) for v in pr(0, t)), tuple(int(v) for v in pr(8, t)), (255, 255, 0), 1)
    for sq in range(64):
        p, t = int(pred[sq]), int(y[sq])
        if p == 0 and t == 0:
            continue
        cx, cy = pr(sq % 8 + 0.5, sq // 8 + 0.5)
        ok = p == t
        txt = LET.get(p, ".") if p else "."
        cv2.putText(im, txt, (int(cx) - 8, int(cy) + 8), 0, 0.62, (0, 0, 0), 4)
        cv2.putText(im, txt, (int(cx) - 8, int(cy) + 8), 0, 0.62, (80, 200, 60) if ok else (60, 60, 255), 2)
        if not ok and t:
            cv2.putText(im, LET[t], (int(cx) + 6, int(cy) - 4), 0, 0.5, (255, 255, 255), 1)
    return im


def mosaic(ims, cols, tile=620, labels=None):
    out = []
    for k, im in enumerate(ims):
        h, w = im.shape[:2]
        s = tile / max(h, w)
        t = cv2.resize(im, (int(w * s), int(h * s)))
        t = cv2.copyMakeBorder(t, 0, tile - t.shape[0], 0, tile - t.shape[1], cv2.BORDER_CONSTANT, value=(255, 255, 255))
        if labels:
            cv2.putText(t, labels[k], (6, 26), 0, 0.75, (0, 0, 0), 4)
            cv2.putText(t, labels[k], (6, 26), 0, 0.75, (255, 255, 255), 2)
        out.append(t)
    while len(out) % cols:
        out.append(np.full_like(out[0], 255))
    return np.vstack([np.hstack(out[i : i + cols]) for i in range(0, len(out), cols)])


def image_slide(name, title, bgr, caption, sub=None):
    fig = new(title)
    ax = fig.add_axes([0.0, 0.0, 1.0, 0.92])
    ax.imshow(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    ax.axis("off")
    if sub:
        fig.text(0.02, 0.915, sub, fontsize=15, color="#444")
    slide(name, fig, caption)
