# ruff: noqa: SIM115
"""How far do pieces lean from their square in the canonical canvas? (headroom / margin design check)

Real: ChessReD2K TRAIN-split boxes (never test). Synthetic: `bbox` in labels.jsonl. Output: percentiles in squares of
upward lean (toward canvas top) and sideways lean of each piece's top-centre relative to its square centre.
  python src/pieces/lean_stats.py data/chessred data/pieces/synth/part0
"""

import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "data"))
sys.path.insert(0, os.path.join(HERE, "..", "board"))
from chessred import ChessReD
from common import grid_points_img

import data as D


def canvas_h(quad):
    return cv2.getPerspectiveTransform(np.asarray(quad, np.float32), D.CANVAS_QUAD)


def stats(up, side, name):
    up, side = np.array(up), np.array(side)
    q = lambda a: np.percentile(a, [5, 50, 90, 99]).round(2).tolist()  # noqa: E731
    print(
        f"{name}: n={len(up)} up% [5,50,90,99]={q(up)}  |side|% [50,90,99]={np.percentile(np.abs(side), [50, 90, 99]).round(2).tolist()}"
    )


def main():
    ds = ChessReD(sys.argv[1])
    tr = set(ds.split_ids("chessred2k/train")) & set(ds.corners)
    up, side = [], []
    for iid in sorted(tr)[::4]:
        c = ds.oriented_corners(iid)
        q, i = D.canonical_quad(c)
        Hc = canvas_h(q)
        perm = D.canvas_perm(i)
        inv = {int(p): k for k, p in enumerate(perm)}
        for p in ds.pieces.get(iid, []):
            sq = (
                D.SQUARE_NAMES.index(p["chessboard_position"].lower()) if hasattr(D, "SQUARE_NAMES") else None
            )
            from geometry import SQUARE_NAMES

            sq = SQUARE_NAMES.index(p["chessboard_position"].lower())
            rc, cc = divmod(inv[sq], 8)
            x, y, w, h = p["bbox"]
            u, v = cv2.perspectiveTransform(np.array([[[x + w / 2, y]]], np.float32), Hc)[0, 0]
            bu, bv = (D.MARG_X + cc + 0.5) * D.S, (D.MARG_TOP + rc + 0.5) * D.S
            up.append((bv - v) / D.S)
            side.append((u - bu) / D.S)
    stats(up, side, "REAL ChessReD2K train")
    for root in sys.argv[2:]:
        up, side = [], []
        for r in D.read_labels(root)[::4]:
            g = grid_points_img(r)
            c = g.reshape(81, 2)[[0, 8, 80, 72]]
            q, i = D.canonical_quad(c)
            Hc = canvas_h(q)
            inv = {int(p): k for k, p in enumerate(D.canvas_perm(i))}
            for p in r["pieces"]:
                rc, cc = divmod(inv[p["r"] * 8 + p["f"]], 8)
                x0, y0, x1, _ = p["bbox"]
                u, v = cv2.perspectiveTransform(np.array([[[(x0 + x1) / 2, y0]]], np.float32), Hc)[0, 0]
                up.append(((D.MARG_TOP + rc + 0.5) * D.S - v) / D.S)
                side.append((u - (D.MARG_X + cc + 0.5) * D.S) / D.S)
        stats(up, side, f"SYNTH {root}")


main()
