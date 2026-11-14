# ruff: noqa: SIM115
"""Label check + contact sheets for ViewCrafter clips (Colab outputs pulled with rclone).

  python src/pieces/real/vc_check.py --root data/pieces/real/views/viewcrafter_samples --board results/pieces/real/base/board/board.pt --out results/pieces/real/views/vc_samples
Per frame: BoardNet-detected corners vs corners projected through the frame's camera (max corner error in squares, best of 4 rotations).
Writes <out>.json (per frame errors), <out>.md (acceptance per target and per frame index) and sheets <out>_sheet_<k>.jpg (frames 0,6,12,18,24 of
each clip with the projected grid and FEN letters; green = White, cyan = Black)."""

import argparse
import glob
import json
import os
import sys
from collections import defaultdict

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "board")]
from geometry import OUTER, apply_h, h_from_corners
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet

LET = "?PNBRQKpnbrqk"
ap = argparse.ArgumentParser()
ap.add_argument("--root", required=True)
ap.add_argument("--board", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--tol", type=float, default=0.25)
a = ap.parse_args()
net = BoardNet().cuda().eval()
net.load_state_dict(torch.load(a.board))


def fen_cells(fen):
    cells = {}
    for i, row in enumerate(fen.split("/")):
        r, f = 7 - i, 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                cells[(f, r)] = ch
                f += 1
    return cells


res, by_t, by_k = [], defaultdict(list), defaultdict(list)
tiles_by_clip = {}
for lp in sorted(glob.glob(f"{a.root}/p*/*/labels.json")):
    L = json.load(open(lp))
    d = os.path.dirname(lp)
    cells = fen_cells(L["fen"])
    row = []
    for fr in L["frames"]:
        k = fr["k"]
        im = cv2.imread(f"{d}/frame_{k:02d}.png")
        grid = np.array(fr["grid"], float)
        gt = np.array([grid[0, 0], grid[0, 8], grid[8, 8], grid[8, 0]])
        lb, A = letterbox(im)
        det = fit_board(board_probs(net, to_input(lb)[None])[0], A)
        err = float("inf")
        if det["ok"] and fr["in_front"]:
            Hinv = np.linalg.inv(h_from_corners(gt))
            err = min(np.linalg.norm(apply_h(Hinv, np.roll(det["corners"], -j, axis=0)) - OUTER, axis=1).max() for j in range(4))
        res.append({"id": L["id"], "target": L["target"], "k": k, "err_sq": err, "selfcheck_px": L["selfcheck_px_render"]})
        by_t[L["target"]].append(err)
        by_k[k].append(err)
        if k in (0, 6, 12, 18, 24):
            v = im.copy()
            for i in range(9):
                cv2.polylines(v, [np.round(grid[i]).astype(np.int32)], False, (0, 0, 255), 1, cv2.LINE_AA)
                cv2.polylines(v, [np.round(grid[:, i]).astype(np.int32)], False, (0, 0, 255), 1, cv2.LINE_AA)
            for (f, r), ch in cells.items():
                p = (grid[r, f] + grid[r + 1, f + 1]) / 2
                cv2.putText(v, ch, (int(p[0]) - 5, int(p[1]) + 5), 0, 0.4, (0, 255, 0) if ch.isupper() else (255, 255, 0), 1)
            cv2.putText(v, f"{L['id']} {L['target']} k{k} err {err:.2f}", (4, 14), 0, 0.45, (255, 255, 255), 2)
            cv2.putText(v, f"{L['id']} {L['target']} k{k} err {err:.2f}", (4, 14), 0, 0.45, (0, 0, 0), 1)
            row.append(cv2.resize(v, (400, 250)))
    if len(row) == 5:
        tiles_by_clip[(L["id"], L["target"])] = np.hstack(row)
json.dump(res, open(a.out + ".json", "w"))
acc = lambda v: 100 * np.mean(np.array(v) <= a.tol)  # noqa: E731
lines = [f"| target | frames | accepted (<= {a.tol} sq) | <= 0.5 sq | median err (sq) | >1 sq |", "|---|---|---|---|---|---|"]
for t, v in sorted(by_t.items()):
    v = np.array(v)
    lines.append(f"| {t} | {len(v)} | {acc(v):.0f}% | {100 * np.mean(v <= 0.5):.0f}% | {np.median(v[np.isfinite(v)]):.2f} | {100 * np.mean(v > 1):.0f}% |")
lines += ["", "| frame k | frames | accepted | median err |", "|---|---|---|---|"]
for k in sorted(by_k):
    if k % 3 == 0:
        v = np.array(by_k[k])
        lines.append(f"| {k} | {len(v)} | {acc(v):.0f}% | {np.median(v[np.isfinite(v)]):.2f} |")
open(a.out + ".md", "w").write("\n".join(lines))
print("\n".join(lines))
keys = sorted(tiles_by_clip)
for s in range(0, len(keys), 6):
    cv2.imwrite(f"{a.out}_sheet_{s // 6}.jpg", np.vstack([tiles_by_clip[k] for k in keys[s : s + 6]]), [cv2.IMWRITE_JPEG_QUALITY, 88])
print("sheets:", (len(keys) + 5) // 6)
