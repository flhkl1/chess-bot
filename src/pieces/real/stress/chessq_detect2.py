# ruff: noqa: SIM115
"""T1 corners (a): fully automatic = multi-scale BoardNet + refinement.  -> results/pieces/real/stress/chessq_auto.json"""
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..")]
from models import BoardNet
from multiscale_detect import best

net = BoardNet().cuda().eval()
net.load_state_dict(torch.load("results/pieces/real/base/board/board.pt"))
out = {}
for line in open("data/pieces/stress/chessq/metadata.jsonl"):
    m = json.loads(line)
    im = cv2.imread(f"data/pieces/stress/chessq/img/{m['id']}.jpg")
    q, info = best(net, im)
    out[m["id"]] = {"corners": None if q is None else np.asarray(q).tolist(), **info}
json.dump(out, open("results/pieces/real/stress/chessq_auto.json", "w"))
print("automatic detection accepted:", sum(v["corners"] is not None for v in out.values()), "/ 50")
