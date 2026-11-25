"""Render per-method board panels (cb-9r03): the photo with the board grid and the predicted piece letter on every occupied square.
Colour: green = right, red = wrong, orange = right type but wrong colour, grey = no ground truth (draft/unconfirmed). Upper-case = white.
  from deck import panel, sheet"""
import cv2, numpy as np
from gt_overlay import homography

LET = "PNBRQK"


def panel(img, corners, pred, y=None, title="", hidden=None, crop=None, scale=1.0):
    im = img.copy()
    H = homography(corners)

    def P(x, yy):
        v = H @ np.array([x, yy, 1.0])
        return int(v[0] / v[2]), int(v[1] / v[2])

    for i in range(9):
        cv2.line(im, P(i, 0), P(i, 8), (255, 255, 255), 1)
        cv2.line(im, P(0, i), P(8, i), (255, 255, 255), 1)
    for s in range(64):
        c = int(pred[s])
        have = y is not None and y[s] >= 0
        x, yy = P(s % 8 + 0.5, s // 8 + 0.5)
        if c == 0 and not (have and y[s] > 0):
            continue
        if have:
            t = int(y[s])
            if c == t:
                col = (0, 200, 0)
            elif c > 0 and t > 0 and (c - 1) % 6 == (t - 1) % 6:
                col = (0, 140, 255)
            else:
                col = (0, 0, 255)
        else:
            col = (160, 160, 160)
        if c == 0:
            txt = "."
        else:
            txt = LET[(c - 1) % 6] if c <= 6 else LET[(c - 1) % 6].lower()
        cv2.putText(im, txt, (x - 9, yy + 9), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
        cv2.putText(im, txt, (x - 9, yy + 9), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
    if crop:
        x0, y0, x1, y1 = crop
        im = im[y0:y1, x0:x1]
    if scale != 1:
        im = cv2.resize(im, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    cv2.rectangle(im, (0, 0), (im.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(im, title, (6, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return im


def sheet(panels, cols=2):
    h = max(p.shape[0] for p in panels)
    w = max(p.shape[1] for p in panels)
    rows = []
    for i in range(0, len(panels), cols):
        r = [cv2.copyMakeBorder(p, 0, h - p.shape[0], 0, w - p.shape[1], cv2.BORDER_CONSTANT) for p in panels[i:i + cols]]
        while len(r) < cols:
            r.append(np.zeros((h, w, 3), np.uint8))
        rows.append(np.hstack(r))
    return np.vstack(rows)
