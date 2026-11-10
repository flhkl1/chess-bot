# ruff: noqa: E741, SIM115, B007, B905, F841
"""Zero-shot evaluation on real ChessReD2K photos (the models never saw a real image).

  python src/pieces/eval_chessred.py --root data/chessred --board results/pieces/board/board.pt \
      --squares results/pieces/squares/squares.pt --out results/pieces/eval_chessred
Reports (a) board detection (BoardNet) vs labelled corners, (b) per-square recognition with ground-truth corners,
(c) end-to-end with detected corners. Orientation (which corner is a1) is taken from the labels; sides use
three rules (see sides.py). Splits: official ChessReD2K test (3 games, same as the real-trained baselines),
the 600-image subset used by src/board/eval_chessred.py, and all 2078 annotated images.
"""

import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "board"))
sys.path.insert(0, os.path.join(HERE, "..", "data"))
from chessred import ChessReD  # noqa: E402
from geometry import OUTER, apply_h, h_from_corners  # noqa: E402
from infer import board_probs, decode_board, fit_board, letterbox, square_forward, to_input  # noqa: E402
from models import BoardNet, SquareNet  # noqa: E402

from data import canonical_quad, canvas_perm, warp_canvas  # noqa: E402

MAXSIDE = 1536
TYPE_SYM = ["", "P", "N", "B", "R", "Q", "K"]


def load_small(ds, iid):
    img = cv2.imread(ds.image_path(iid))
    s = MAXSIDE / max(img.shape[:2])
    return cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA), s


class Stage1(Dataset):
    def __init__(self, ds, ids):
        self.ds, self.ids = ds, ids

    def __len__(self):
        return len(self.ids)

    def __getitem__(self, k):
        img, s = load_small(self.ds, self.ids[k])
        lb, A = letterbox(img)
        return to_input(lb), torch.from_numpy(A), s


class Stage2(Dataset):
    def __init__(self, ds, ids, pred):
        self.ds, self.ids, self.pred = ds, ids, pred

    def __len__(self):
        return len(self.ids)

    def __getitem__(self, k):
        iid = self.ids[k]
        img, s = load_small(self.ds, iid)
        gt = self.ds.oriented_corners(iid) * s  # a1,h1,h8,a8
        res = []
        for c in (gt, self.pred[k]):
            if c is None:
                res.append((torch.zeros(3, 640, 640), np.zeros(64, int)))
                continue
            q, i = canonical_quad(c)
            cv = warp_canvas(img, q)
            x = torch.from_numpy(cv).permute(2, 0, 1).float() / 255.0
            res.append(((x - 0.5) / 0.25, canvas_perm(i)))
        return res[0][0], res[1][0], torch.from_numpy(res[0][1]), torch.from_numpy(res[1][1])


def best_rotation(pred_cyc, gt):
    """Rotate the cyclic predicted corners so they line up with GT (a1,h1,h8,a8); returns (rotated, k)."""
    best = None
    for k in range(4):
        r = np.roll(pred_cyc, -k, axis=0)
        e = np.linalg.norm(r - gt, axis=1).max()
        if best is None or e < best[0]:
            best = (e, r, k)
    return best[1], best[2]


def plane_err_sq(gt, pred):
    H = h_from_corners(gt)
    return np.linalg.norm(apply_h(np.linalg.inv(H), pred) - OUTER, axis=1)


def score_boards(preds, labels):
    """preds: list of (typ, side) in chess order; labels: list of 64-vectors of 13-class ids (ChessReD order
    empty,P,N,B,R,Q,K,p,n,b,r,q,k). Returns dict of metrics."""
    sq13, boards13, sqtype, boards_type, occ_ok, nerr = [], [], [], [], [], []
    for (typ, side), y in zip(preds, labels, strict=True):
        ytype = np.where(y == 0, 0, np.where(y <= 6, y, y - 6))
        yside = np.where(y == 0, -1, np.where(y <= 6, 0, 1))
        p13 = np.where(typ == 0, 0, typ + 6 * (side == 1))
        sq13.append(p13 == y)
        sqtype.append(typ == ytype)
        occ_ok.append((typ > 0) == (y > 0))
        boards13.append((p13 == y).all())
        boards_type.append((typ == ytype).all())
        nerr.append(64 - (p13 == y).sum())
    return {
        "squares_13class": float(np.mean(sq13)),
        "boards_13class": float(np.mean(boards13)),
        "mean_wrong_squares_per_board": float(np.mean(nerr)),
        "squares_type_only": float(np.mean(sqtype)),
        "boards_type_only": float(np.mean(boards_type)),
        "squares_occupancy": float(np.mean(occ_ok)),
        "n_boards": len(labels),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="data/chessred")
    ap.add_argument("--board", required=True)
    ap.add_argument("--squares", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=0)
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--board_only", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    ds = ChessReD(a.root)
    all_ids = sorted(ds.corners)
    test_ids = sorted(set(ds.split_ids("chessred2k/test")) & set(all_ids))
    sub600 = sorted(int(i) for i in np.random.default_rng(0).choice(all_ids, 600, replace=False))
    ids = all_ids if not a.n else all_ids[:: max(1, len(all_ids) // a.n)]
    bn = BoardNet().cuda().eval()
    bn.load_state_dict(torch.load(a.board))
    sn = SquareNet().cuda().eval()
    if not a.board_only:
        sn.load_state_dict(torch.load(a.squares))
    # stage 1: board detection
    preds = []
    for x, A, s in DataLoader(Stage1(ds, ids), batch_size=16, num_workers=a.workers):
        pr = board_probs(bn, x)
        for p, A_, s_ in zip(pr, A.numpy(), s.numpy(), strict=True):
            preds.append(fit_board(p, A_))
    det = {}
    rows = []
    for iid, d in zip(ids, preds, strict=True):
        gt = ds.oriented_corners(iid)
        r = {
            "id": int(iid),
            "game": int(ds.images[iid]["game_id"]),
            "ok": d["ok"],
            "score": d["score"],
            "n_matched": d["n_matched"],
        }
        if d["ok"]:
            s = MAXSIDE / max(ds.images[iid]["height"], ds.images[iid]["width"])
            pc = d["corners"] / s  # full-res px
            rot, k = best_rotation(pc, gt)
            e = plane_err_sq(gt, rot)
            r.update(err_sq=float(e.max()), err_px=float(np.linalg.norm(rot - gt, axis=1).max()), k=k)
            det[iid] = d["corners"][(np.arange(4) + k) % 4] if False else np.roll(d["corners"], -k, axis=0)
        else:
            r.update(err_sq=float("inf"), err_px=float("inf"))
        rows.append(r)
    gated = {}
    for name, sp in (("all_annotated", all_ids), ("subset_600_same_as_board_baseline", sub600)):
        sel = [r for r in rows if r["id"] in set(sp)]
        for th in (0, 20, 30, 40, 50):
            g = [r for r in sel if r["n_matched"] >= th]
            if g:
                es = np.array([r["err_sq"] for r in g])
                gated[f"{name}|n_matched>={th}"] = {
                    "coverage": len(g) / len(sel),
                    "success_0.1sq": float(np.mean(es <= 0.1)),
                    "success_0.25sq": float(np.mean(es <= 0.25)),
                }
    if a.board_only:
        os.makedirs(a.out, exist_ok=True)
        json.dump(rows, open(os.path.join(a.out, "board_rows.json"), "w"))
        json.dump(gated, open(os.path.join(a.out, "board_gated.json"), "w"), indent=1)
        print(json.dumps(gated, indent=1))
        return
    # stage 2: squares with GT corners and with detected corners
    pred_list = [det.get(i) for i in ids]
    res_gt, res_det = {}, {}
    for rule in ("lum", "start", "oracle"):
        res_gt[rule], res_det[rule] = {}, {}
    out_rows = {}
    for xg, xp, pg, pp, idx in _batches(ds, ids, pred_list, a.workers):
        og, op = square_forward(sn, xg), (square_forward(sn, xp) if xp is not None else None)
        for b in range(len(idx)):
            iid = ids[idx[b]]
            for tag, o, perm in (("gt", og, pg[b]), ("det", op, pp[b])):
                if o is None or iid not in det and tag == "det":
                    continue
                ob = {k: v[b] for k, v in o.items()}
                for rule in ("lum", "start", "oracle"):
                    typ, side, occ, cl = decode_board(ob, perm.numpy(), rule)
                    if rule == "oracle":  # best of the two cluster->side assignments, per board
                        y = ds.labels(iid)
                        ysd = np.where(y == 0, -1, np.where(y <= 6, 0, 1))
                        side = np.where(typ > 0, cl, -1)
                        m = (typ > 0) & (ysd >= 0)
                        if (side[m] != ysd[m]).sum() > (1 - side[m] != ysd[m]).sum():
                            side = np.where(typ > 0, 1 - cl, -1)
                    out_rows.setdefault((tag, rule), {})[iid] = (typ, side)
    result = {"board_detection": {}, "board_detection_gated": gated, "squares": {}}
    splits = {"test_3_games": test_ids, "subset_600_same_as_board_baseline": sub600, "all_annotated": all_ids}
    for name, sp in splits.items():
        sp = [i for i in sp if i in set(ids)]
        sel = [r for r in rows if r["id"] in set(sp)]
        if not sel:
            continue
        es = np.array([r["err_sq"] for r in sel])
        ep = np.array([r["err_px"] for r in sel])
        result["board_detection"][name] = {
            "n": len(sel),
            "found": float(np.mean([r["ok"] for r in sel])),
            "success_max_corner_err_le_0.1sq": float(np.mean(es <= 0.1)),
            "success_le_0.25sq": float(np.mean(es <= 0.25)),
            "success_le_0.5sq": float(np.mean(es <= 0.5)),
            "median_err_sq": float(np.median(es)),
            "median_err_px_3072": float(np.median(ep)),
        }
        for tag in ("gt", "det"):
            for rule in ("lum", "start", "oracle"):
                d = out_rows.get((tag, rule), {})
                got = [i for i in sp if i in d]
                if not got:
                    continue
                result["squares"][f"{name}|corners={tag}|side_rule={rule}"] = score_boards(
                    [d[i] for i in got], [ds.labels(i) for i in got]
                ) | {"n_of_split_with_result": f"{len(got)}/{len(sp)}"}
    import pickle

    pickle.dump(out_rows, open(os.path.join(a.out, "preds.pkl"), "wb"))
    json.dump(rows, open(os.path.join(a.out, "board_rows.json"), "w"))
    json.dump(result, open(os.path.join(a.out, "metrics.json"), "w"), indent=1)
    print(json.dumps(result, indent=1))


def _batches(ds, ids, pred, workers, bs=6):
    d = Stage2(ds, ids, pred)
    pos = 0
    for xg, xp, pg, pp in DataLoader(d, batch_size=bs, num_workers=workers):
        idx = list(range(pos, pos + len(xg)))
        pos += len(xg)
        yield xg, xp, pg, pp, idx


if __name__ == "__main__":
    main()
