# ruff: noqa: SIM115
"""T1: score a trained SquareNet (zero-shot, ImageNet-init real-trained BASE by default) on ChessQ Test.
  dibs submit ... -- python src/pieces/real/stress/chessq_score.py --squares results/pieces/real/base/squares/squares.pt --tag base
Inputs: corners (chessq_auto.json = fully automatic; chessq_corners_final.json = verified by eye), photos data/pieces/stress/chessq/img, labels metadata.jsonl.
Orientation: (i) automatic rule = a1 dark / h1 light for White (light squares must be on each player's right) + White's pieces side; (ii) best of 4 rotations by
occupancy agreement with the labels (OPTIMISTIC: uses ground truth). Side colours: 'lum' rule (lighter piece cluster = White). Output: results/pieces/real/stress/chessq_<tag>.json."""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas
from infer import decode_board, square_forward
from models import SquareNet
from pose import focal_elev, nadir_canvas

ap = argparse.ArgumentParser()
ap.add_argument("--squares", required=True)
ap.add_argument("--tag", required=True)
ap.add_argument("--arch", default="squares")
ap.add_argument("--verified_json", default="chessq_corners_final.json", help="verified corners file in results/pieces/real/stress/ (key: verified)")
ap.add_argument("--auto_json", default="chessq_auto.json", help="automatic corners file (in results/pieces/real/stress/)")
a = ap.parse_args()
from crop_models import make_net  # noqa: E402

sn = make_net(a.arch).cuda().eval()
sn.load_state_dict(torch.load(a.squares))
R = "results/pieces/real/stress"
M = {m["id"]: m for m in map(json.loads, open("data/pieces/stress/chessq/metadata.jsonl"))}
auto = json.load(open(f"{R}/{a.auto_json}"))
ver = json.load(open(f"{R}/{a.verified_json}"))["verified"]


def gt13(m):
    """ChessQ labels are FEN order a8..h1 -> our index r*8+f."""
    y = np.zeros(64, int)
    for k, v in enumerate(m["labels"]):
        row, f = divmod(k, 8)
        y[(7 - row) * 8 + f] = v
    return y


def lum_of_cells(img, quad, perm):
    """Median luminance of each chess square's central patch (index in chess order) from the canvas -> used for the light/dark rule."""
    return None


def auto_orientation(out_c, canvas_rgb, quad_img, rolled):
    """Rule (i). out_c: raw net outputs of this photo (canvas cell order). Returns k (rotation index) chosen without labels."""
    g = cv2.cvtColor(canvas_rgb, cv2.COLOR_BGR2GRAY).astype(float)
    S, mx, mt = 56, (640 / 56 - 8) / 2, 2.7
    cell = np.zeros(64)
    for rc in range(8):
        for cc in range(8):
            y0, x0 = int((mt + rc + 0.3) * S), int((mx + cc + 0.3) * S)
            cell[rc * 8 + cc] = np.median(g[y0 : y0 + int(0.4 * S), x0 : x0 + int(0.4 * S)])
    best = []
    for k in range(4):
        q, i = canonical_quad(np.roll(rolled, -k, axis=0))
        perm = canvas_perm(i)
        sq_lum = np.zeros(64)
        sq_lum[perm] = cell
        r, f = np.divmod(np.arange(64), 8)
        dark = sq_lum[(f + r) % 2 == 0].mean()
        light = sq_lum[(f + r) % 2 == 1].mean()
        typ, side, occ, cl = decode_board(out_c, perm, "lum")
        occupied = typ > 0
        white_rank = (np.arange(64) // 8)[(side == 0) & occupied]
        black_rank = (np.arange(64) // 8)[(side == 1) & occupied]
        wr = white_rank.mean() if len(white_rank) else 3.5
        br = black_rank.mean() if len(black_rank) else 3.5
        best.append((light - dark, br - wr, k))  # light-minus-dark contrast must be positive; White nearer rank 1 means br - wr > 0
    # candidates: the two rotations with light squares lighter; break the tie by White's side
    cand = sorted(best, key=lambda t: -t[0])[:2]
    return max(cand, key=lambda t: t[1])[2]


def score(pred, y):
    t = np.where(pred[0] == 0, 0, pred[0] + 6 * (pred[1] == 1))
    return t, int((t == y).sum())


rows = []
for scenario, src in (("auto", {i: v["corners"] for i, v in auto.items()}), ("verified", {i: v["corners"] for i, v in ver.items()})):
    for pid in sorted(M):
        m, y = M[pid], gt13(M[pid])
        c = src.get(pid)
        rec = {"id": pid, "scenario": scenario, "set": m["chess_set_type"], "markers": m["markers"], "similar": m["training_similarity"]}
        if c is None:
            rec.update(detected=False)
            rows.append(rec)
            continue
        im = cv2.imread(f"data/pieces/stress/chessq/img/{pid}.jpg")
        rolled = order_ccw_visual(np.asarray(c, float))
        q0, i0 = canonical_quad(rolled)
        canvas = warp_canvas(im, q0)
        x = torch.from_numpy(canvas).permute(2, 0, 1).float()[None] / 255.0
        if getattr(sn, "needs_nadir", False):
            hh, ww = im.shape[:2]
            f = focal_elev(rolled, ww, hh)[0]
            K = np.array([[f, 0, ww / 2], [0, f, hh / 2], [0, 0, 1.0]])
            with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
                o = {k: v.float().cpu().numpy() for k, v in sn(((x - 0.5) / 0.25).cuda(), torch.from_numpy(nadir_canvas(rolled, K, q0))[None].cuda()).items()}
        else:
            o = square_forward(sn, (x - 0.5) / 0.25)
        oc = {k: v[0] for k, v in o.items()}
        res = []
        for k in range(4):
            _, ik = canonical_quad(np.roll(rolled, -k, axis=0))
            typ, side, occ, cl = decode_board(oc, canvas_perm(ik), "lum")
            pred13 = np.where(typ == 0, 0, typ + 6 * (side == 1))
            res.append(pred13)
        k_auto = auto_orientation(oc, canvas, im, rolled)
        occ_agree = [int(((p > 0) == (y > 0)).sum()) for p in res]
        k_best = int(np.argmax(occ_agree))
        rec.update(detected=True, k_auto=int(k_auto), k_best=k_best, y=y.tolist(), pred_auto=res[k_auto].tolist(), pred_best=res[k_best].tolist(), occ_agree=occ_agree)
        rows.append(rec)
os.makedirs(R, exist_ok=True)
json.dump(rows, open(f"{R}/chessq_{a.tag}.json", "w"))
for sc in ("auto", "verified"):
    for ori in ("auto", "best"):
        rs = [r for r in rows if r["scenario"] == sc]
        acc = []
        for r in rs:
            if not r["detected"]:
                acc.append(0)
            else:
                acc.append(int((np.array(r["pred_" + ori]) == np.array(r["y"])).sum()))
        acc = np.array(acc)
        print(f"{sc:9s} orientation={ori:5s} photos {len(rs)} detected {sum(r['detected'] for r in rs)}: squares {100 * acc.sum() / (64 * len(rs)):.1f}%  exact {np.sum(acc == 64)}/{len(rs)}  mean wrong {np.mean(64 - acc):.2f}")
