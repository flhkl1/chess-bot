# ruff: noqa: SIM115
"""Time one full board read (board detection + rectify + 64-square recognition) on an image from data/chessred."""

import sys
import time

import cv2
import numpy as np
import torch

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from infer import board_probs, decode_board, fit_board, letterbox, square_forward, to_input
from models import BoardNet, SquareNet

from data import canonical_quad, canvas_perm, warp_canvas

img = cv2.resize(cv2.imread(sys.argv[1]), (1536, 1536))
bn = BoardNet().cuda().eval()
bn.load_state_dict(torch.load(sys.argv[2]))
sn = SquareNet().cuda().eval()
sn.load_state_dict(torch.load(sys.argv[3]))


def read():
    lb, A = letterbox(img)
    d = fit_board(board_probs(bn, to_input(lb)[None])[0], A)
    q, i = canonical_quad(d["corners"])
    cv = warp_canvas(img, q)
    x = (torch.from_numpy(cv).permute(2, 0, 1).float()[None] / 255 - 0.5) / 0.25
    o = square_forward(sn, x)
    return decode_board({k: v[0] for k, v in o.items()}, canvas_perm(i))


for _ in range(3):
    read()
torch.cuda.synchronize()
t = time.time()
for _ in range(20):
    read()
print(f"{(time.time() - t) / 20 * 1000:.0f} ms per board (1536px input, RTX 4060 Laptop, fp16)")
print(
    "params: board",
    sum(p.numel() for p in bn.parameters()),
    "squares",
    sum(p.numel() for p in sn.parameters()),
    np.pi * 0,
)
