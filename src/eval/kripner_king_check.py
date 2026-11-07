"""End-to-end check on Kripner's real frames: detected board -> 64 crops -> occupancy CNN (trained on
ChessReD only) -> is the king where meta/moves.json says it is?

At the first frame of an episode the king stands on the move's source square; at the last frame it stands
on the target square (after a successful move). Only one piece is on the board, so the most-occupied
square should be the king's square. The arm can cover squares near the ready pose, which shows up as extra
'occupied' squares.

  python kripner_king_check.py --crops ../../results/board_kripner/crops.npz \
      --model ../../results/classifier_chessred_occ/model.pt --moves ../../data/kripner_king/meta/moves.json
"""

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "classifier"))
sys.path.insert(0, os.path.join(HERE, "..", "board"))
from geometry import SQUARE_NAMES
from train import device, make_model, to_tensor

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--crops", default="../../results/board_kripner/crops.npz")
    ap.add_argument("--model", default="../../results/classifier_chessred_occ/model.pt")
    ap.add_argument("--arch", default="resnet18")
    ap.add_argument("--moves", default="../../data/kripner_king/meta/moves.json")
    ap.add_argument("--outcomes", default="../../data/kripner_king/meta/outcomes.json")
    ap.add_argument("--out", default="../../results/kripner_king_check")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    d = np.load(a.crops)
    X, keys = d["X"], d["keys"]  # X: (n_frames, 64, h, w, 3) BGR; keys: (ep, frame, n)
    moves = json.loads(Path(a.moves).read_text())["moves"]
    outcomes = json.loads(Path(a.outcomes).read_text())["outcomes"]
    dev = device()
    model = make_model(a.arch, 2).to(dev)
    model.load_state_dict(torch.load(a.model, map_location=dev))
    model.eval()
    rows = []
    with torch.no_grad():
        for (ep, fr, n), crops in zip(keys, X, strict=True):
            ep, fr, n = int(ep), int(fr), int(n)
            if fr not in (0, n - 1):
                continue  # mid-episode the king is in the gripper
            mv = moves[str(ep)]
            want = mv["source"] if fr == 0 else mv["target"]
            p = torch.softmax(model(to_tensor(crops, False).to(dev)), 1)[:, 1].cpu().numpy()
            top = SQUARE_NAMES[int(p.argmax())]
            rows.append(
                {
                    "ep": ep,
                    "frame": "first" if fr == 0 else "last",
                    "expected": want,
                    "top1": top,
                    "top1_ok": top == want,
                    "p_expected": float(p[SQUARE_NAMES.index(want)]),
                    "n_occupied": int((p > 0.5).sum()),
                    "outcome": outcomes.get(str(ep)),
                    "occupied": [SQUARE_NAMES[i] for i in np.nonzero(p > 0.5)[0]],
                }
            )
    Path(os.path.join(a.out, "rows.json")).write_text(json.dumps(rows, indent=1))
    good = [r for r in rows if r["outcome"] == "good"]
    L = [
        f"King check on {len(good)} frames (first + last frame of {len(set(r['ep'] for r in good))} successful episodes).",
        "",
        f"- most-occupied square == king's square from moves.json: **{np.mean([r['top1_ok'] for r in good]):.1%}**",
        f"- king's square predicted occupied (p > 0.5): {np.mean([r['p_expected'] > 0.5 for r in good]):.1%}",
        f"- squares predicted occupied per frame: median {np.median([r['n_occupied'] for r in good]):.0f} "
        f"(1 expected; extras are mostly the arm)",
        f"- first frames: {np.mean([r['top1_ok'] for r in good if r['frame'] == 'first']):.1%}, "
        f"last frames: {np.mean([r['top1_ok'] for r in good if r['frame'] == 'last']):.1%}",
    ]
    md = "\n".join(L)
    Path(os.path.join(a.out, "summary.md")).write_text(md + "\n")
    print(md)
