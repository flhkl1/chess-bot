"""Fenit ground truth for ALL fetched photos (src/pieces/real/stress/fenit_build.py handled the 122 with a FEN in the file name). For the timestamp-named photos there is no FEN, so
the labels come from the piece boxes: each box's base point is mapped through the board-keypoint homography (unmirrored winding) to a square; the board's a1 is unknown
(arbitrary rotation, harmless: per-square recognition does not use the square names). Consistency check: >= 3 boxes, every base point inside the board, no two pieces on one
square, exactly one board; otherwise dropped with the reason. Output data/pieces/stress/fenit/gt_all.json = {gt: {stem: {corners, y, f, elev, W, H, n_pieces, fen: bool}}, dropped}."""
import json
import os
import sys

import cv2
import numpy as np

sys.path[:0] = ["src/pieces/real/stress"]
from fenit_labels import CHESS13, D, OUTER, base_point, orient, parse_fen, parse_txt, shoelace
from pose import focal_elev

g = json.load(open(f"{D}/gt.json"))
gt = {k: {**v, "fen": True} for k, v in g["gt"].items()}
dropped = dict(g["dropped"])
norm = lambda s: s.rsplit(".", 1)[0].replace("-", "_").rsplit(" ", 1)[0]  # noqa: E731
tx = {norm(f): f for f in os.listdir(f"{D}/txt") if f.endswith(".txt")}
for f in sorted(os.listdir(f"{D}/img")):
    st = f[:-4]
    if st in gt or st in dropped or st not in tx:
        continue
    im = cv2.imread(f"{D}/img/{f}")
    H, W = im.shape[:2]
    try:
        board, pieces = parse_txt(f"{D}/txt/{tx[st]}", W, H)
    except Exception as e:  # noqa: BLE001
        dropped[st] = f"label unreadable: {e!r}"[:60]
        continue
    if board is None:
        dropped[st] = "no board label"
        continue
    try:
        yf = parse_fen(st)
    except (KeyError, IndexError):
        yf = None
    if yf is not None and any(c.isalpha() for c in st):  # FEN-named photo: the FEN procedure of fenit_build.py (orientation from the boxes, 100% agreement and equal counts required)
        n_p = int((yf > 0).sum())
        n_ok, k, rot = orient(board, pieces, yf)
        if n_p < 3:
            dropped[st] = f"FEN has {n_p} pieces"
        elif n_ok != n_p or len(pieces) != n_p:
            dropped[st] = f"label/FEN disagree: {n_ok}/{n_p} pieces agree, {len(pieces)} boxes"
        else:
            f_, el = focal_elev(rot, W, H)
            gt[st] = {"corners": rot.tolist(), "y": yf.tolist(), "f": f_, "elev": el, "W": W, "H": H, "n_pieces": n_p, "fen": True}
        continue
    if shoelace(board) > 0:
        board = board[::-1].copy()
    Hm = cv2.getPerspectiveTransform(np.asarray(board, np.float32), OUTER)
    y = np.zeros(64, int)
    bad = None
    for p in pieces:
        b = cv2.perspectiveTransform(base_point(p).reshape(1, 1, 2).astype(np.float32), Hm).reshape(2)
        fi, ri = int(np.floor(b[0])), int(np.floor(b[1]))
        if not (0 <= fi < 8 and 0 <= ri < 8):
            bad = "piece outside board"
        elif y[ri * 8 + fi]:
            bad = "two pieces on one square"
        else:
            y[ri * 8 + fi] = CHESS13[p["cls"]]
    if len(pieces) < 3:
        bad = bad or f"{len(pieces)} pieces"
    if bad:
        dropped[st] = bad
        continue
    f_, el = focal_elev(board, W, H)
    gt[st] = {"corners": board.tolist(), "y": y.tolist(), "f": f_, "elev": el, "W": W, "H": H, "n_pieces": int((y > 0).sum()), "fen": False}
json.dump({"gt": gt, "dropped": dropped}, open(f"{D}/gt_all.json", "w"))
el = np.array([v["elev"] for v in gt.values()])
print(len(gt), "kept (", sum(v["fen"] for v in gt.values()), "with FEN );", len(dropped), "dropped; elevation bins:", {f"{a}-{b}": int(((el >= a) & (el < b)).sum()) for a, b in ((0, 30), (30, 45), (45, 65), (65, 91))})
