"""Build the Fenit ground truth for the fetched photos: oriented corners (a1,h1,h8,a8), 64 labels (our r*8+f index, classes 1-6 White PNBRQK, 7-12 Black), f and elevation
from the corners. Consistency check (see fenit_labels.py): kept only if 100% of the labelled pieces fall on the square the FEN says, the box count equals the FEN piece
count and the FEN has >= 3 pieces. Output data/pieces/stress/fenit/gt.json (+ printed list of dropped photos with the reason)."""
import json
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fenit_labels import D, orient, parse_fen, parse_txt
from pose import focal_elev

norm = lambda s: s.rsplit(".", 1)[0].replace("-", "_").rsplit(" ", 1)[0]  # noqa: E731
tx = {norm(f): f for f in os.listdir(f"{D}/txt") if f.endswith(".txt")}
sel = {f[:-4]: {"label": tx[f[:-4]]} for f in os.listdir(f"{D}/img") if f[:-4] in tx}
gt, dropped = {}, {}
for st, m in sorted(sel.items()):
    p = f"{D}/img/{st}.jpg"
    if not os.path.exists(p):
        continue
    im = cv2.imread(p)
    H, W = im.shape[:2]
    try:
        y = parse_fen(st)
    except KeyError:
        dropped[st] = 'file name is not a FEN'
        continue
    n_p = int((y > 0).sum())
    board, pieces = parse_txt(f"{D}/txt/{m['label']}", W, H)
    if board is None:
        dropped[st] = "no board label"
        continue
    n_ok, k, rot = orient(board, pieces, y)
    if n_p < 3:
        dropped[st] = f"FEN has {n_p} pieces"
    elif n_ok != n_p or len(pieces) != n_p:
        dropped[st] = f"label/FEN disagree: {n_ok}/{n_p} pieces agree, {len(pieces)} boxes"
    else:
        f, el = focal_elev(rot, W, H)
        gt[st] = {"corners": rot.tolist(), "y": y.tolist(), "f": f, "elev": el, "W": W, "H": H, "n_pieces": n_p}
json.dump({"gt": gt, "dropped": dropped}, open(f"{D}/gt.json", "w"))
print(len(gt), "kept;", len(dropped), "dropped:", dropped)
import numpy as np  # noqa: E402

el = np.array([g["elev"] for g in gt.values()])
print("elevation deg: min %.0f median %.0f max %.0f" % (el.min(), np.median(el), el.max()), " bins:", {f"{a}-{b}": int(((el >= a) & (el < b)).sum()) for a, b in ((0, 30), (30, 45), (45, 65), (65, 91))})
