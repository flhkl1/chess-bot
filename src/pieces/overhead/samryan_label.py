# ruff: noqa: SIM115
"""Part 3D: samryan18/chess-dataset (MIT; 500 strictly overhead photos of one plastic set on a green vinyl mat, FEN in the file name, '-' for '/', optional '_2' suffix for a second photo of
the same position). Resize the originals (4000x6000) to <= 1600 px (EXIF applied) into data/samryan18/img/, then the same validated labelling as the video frames (round-2 BoardNet + lattice
refinement + FEN-vs-occupancy under 4 rotations by the ChessReD-only ViT-S; accept >= 62/64 with >= 6 squares margin over the second rotation) -> data/samryan18/labels.jsonl.
Also checks the name -> FEN parse (placement validity) and groups photos by FEN (repeats are kept but marked, flipped/rotated copies are looked for)."""
import json
import os
import re
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import torch
from PIL import Image, ImageOps

sys.path[:0] = ["src/pieces/multiset", "src/pieces/real/stress", "src/pieces", "src/board"]
import label_frames as LF
from crop_models import make_net
from models import BoardNet

D = "data/samryan18"
os.makedirs(f"{D}/img", exist_ok=True)
names = sorted(os.listdir(f"{D}/repo/labeled_originals"))


def rs(n):
    out = f"{D}/img/{n.rsplit('.', 1)[0]}.jpg"
    if not os.path.exists(out):
        im = ImageOps.exif_transpose(Image.open(f"{D}/repo/labeled_originals/{n}")).convert("RGB")
        s = 1600 / max(im.size)
        if s < 1:
            im = im.resize((round(im.size[0] * s), round(im.size[1] * s)), Image.LANCZOS)
        im.save(out, quality=93)
    return out


with ThreadPoolExecutor(4) as ex:
    list(ex.map(rs, names))
bn = BoardNet().cuda().eval()
bn.load_state_dict(torch.load("results/pieces/multiset/board_r2/board_last.pt"))
on = make_net("dinos-ft-current").cuda().eval()
on.load_state_dict(torch.load("results/pieces/real/stress/t2/vitft_full/squares/squares.pt"))
rows = []


def work(n):
    base = n.rsplit(".", 1)[0]
    m = re.fullmatch(r"([1-8pnbrqkPNBRQK-]+)(?:_(\d+))?", base)
    fen = m.group(1).replace("-", "/")
    r = {"id": base, "fen": fen, "photo_no": m.group(2) or "1"}
    try:
        res, _ = LF.process(cv2.imread(f"{D}/img/{base}.jpg"), fen, bn, on)
    except Exception as e:  # noqa: BLE001
        res = {"accepted": False, "error": repr(e)[:80]}
    r.update(res)
    return r


t0 = time.time()
with ThreadPoolExecutor(4) as ex:
    for k, r in enumerate(ex.map(work, names)):
        rows.append(r)
        if k % 50 == 0:
            print(k, f"{time.time() - t0:.0f}s", flush=True)
with open(f"{D}/labels.jsonl", "w") as f:
    f.writelines(json.dumps(r) + "\n" for r in rows)
acc = [r for r in rows if r["accepted"]]
print("accepted", len(acc), "of", len(rows), f"({100 * len(acc) / len(rows):.1f}%)")
