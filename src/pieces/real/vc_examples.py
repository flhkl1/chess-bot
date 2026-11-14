# ruff: noqa: SIM115
"""feh-ready PNG of ViewCrafter examples (elevation and azimuth clips): frames 0,6,12,18,24 with the projected grid + FEN letters and the
BoardNet agreement error per frame.  python src/pieces/real/vc_examples.py OUT.png clip_dir [clip_dir ...] (needs the LAO/BASE board model)"""

import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "board")]
from geometry import OUTER, apply_h, h_from_corners
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet

net = BoardNet().cuda().eval()
net.load_state_dict(torch.load("results/pieces/real/base/board/board.pt"))
rows = []
for d in sys.argv[2:]:
    L = json.load(open(f"{d}/labels.json"))
    cells = {}
    for i, row in enumerate(L["fen"].split("/")):
        r, f = 7 - i, 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                cells[(f, r)] = ch
                f += 1
    tiles = []
    for k in (0, 6, 12, 18, 24):
        im = cv2.imread(f"{d}/frame_{k:02d}.png")
        grid = np.array(L["frames"][k]["grid"], float)
        gt = np.array([grid[0, 0], grid[0, 8], grid[8, 8], grid[8, 0]])
        lb, A = letterbox(im)
        det = fit_board(board_probs(net, to_input(lb)[None])[0], A)
        err = min(np.linalg.norm(apply_h(np.linalg.inv(h_from_corners(gt)), np.roll(det["corners"], -j, axis=0)) - OUTER, axis=1).max() for j in range(4)) if det["ok"] else float("nan")
        v = cv2.resize(im, (640, 400), interpolation=cv2.INTER_CUBIC)
        g = grid * [640 / im.shape[1], 400 / im.shape[0]]
        for i in range(9):
            cv2.polylines(v, [np.round(g[i]).astype(np.int32)], False, (0, 0, 255), 1, cv2.LINE_AA)
            cv2.polylines(v, [np.round(g[:, i]).astype(np.int32)], False, (0, 0, 255), 1, cv2.LINE_AA)
        for (f, r), ch in cells.items():
            p = (g[r, f] + g[r + 1, f + 1]) / 2
            cv2.putText(v, ch, (int(p[0]) - 6, int(p[1]) + 6), 0, 0.5, (0, 255, 0) if ch.isupper() else (255, 255, 0), 1, cv2.LINE_AA)
        lab = f"photo {L['id']}  {L['target']}  frame {k}  corner err vs detector {err:.2f} sq"
        cv2.putText(v, lab, (6, 18), 0, 0.55, (255, 255, 255), 3)
        cv2.putText(v, lab, (6, 18), 0, 0.55, (0, 0, 0), 1)
        tiles.append(v)
    rows.append(np.hstack(tiles))
cv2.imwrite(sys.argv[1], np.vstack(rows))
print("wrote", sys.argv[1], np.vstack(rows).shape)
