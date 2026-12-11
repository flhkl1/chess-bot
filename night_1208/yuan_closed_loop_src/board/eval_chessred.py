"""B4: board detector on real photos with hand-labelled corners (ChessReD2K).

The detector has never seen ChessReD, so every annotated image is a fair test image.
For each image: downscale to --side px, run detect.detect() with no prior (global search),
compare the 4 outer corners to the labels.

A bare chessboard is symmetric under a 180-degree turn (a1 and h8 are both dark), so the
detector cannot know which side is White's from the board alone. We score corner position
up to that flip (`err_*`), and separately report `rot90_wrong`: the detector put the
grid 90 degrees off, which the parity check is supposed to prevent.

Errors are reported in full-resolution px (3072x3072 photos) and in squares (fraction of
one square's side, measured on the board plane), which is resolution-independent.

  python eval_chessred.py --root ../../data/chessred --out ../../results/board_chessred2k
"""

import argparse
import json
import os
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "data"))
import detect
from geometry import OUTER, apply_h, h_from_corners, rotate_corner_order

_DS = None


def _init(root):
    global _DS
    cv2.setNumThreads(1)
    from chessred import ChessReD

    _DS = ChessReD(root)


def plane_err_sq(H_true, corners_pred):
    p = apply_h(np.linalg.inv(H_true), corners_pred)
    return np.linalg.norm(p - OUTER, axis=1)


def run_one(args):
    iid, side = args
    ds = _DS
    img = cv2.imread(ds.image_path(iid))
    s = side / max(img.shape[:2])
    small = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    c_true = ds.oriented_corners(iid)  # full-res px, a1,h1,h8,a8
    H_true = h_from_corners(c_true)
    t = time.time()
    d = detect.detect(small)
    r = {
        "id": int(iid),
        "game": int(ds.images[iid].get("game_id", -1)),
        "n_pieces": len(ds.pieces.get(iid, [])),
        "ok": bool(d["ok"]),
        "score": float(d["score"]),
        "method": d["method"],
        "sec": time.time() - t,
        "sq_px": float(np.mean(np.linalg.norm(np.diff(np.vstack([c_true, c_true[:1]]), axis=0), axis=1)) / 8),
    }
    if d["corners"] is None:
        r.update(
            err_px=float("inf"),
            err_sq=float("inf"),
            rot90_wrong=None,
            flipped=None,
            center_err_sq=float("inf"),
            center_err_sq_max=float("inf"),
        )
        return r
    c = d["corners"] / s
    best = None
    for k in range(4):
        ck = rotate_corner_order(c, k)
        e_px = np.linalg.norm(ck - c_true, axis=1)
        e_sq = plane_err_sq(H_true, ck)
        if best is None or e_px.max() < best[0].max():
            best = (e_px, e_sq, k)
    e_px, e_sq, k = best
    # where the 64 square centres land (what the robot uses), on the board plane, in squares
    ctr = np.array([[f + 0.5, r_ + 0.5] for r_ in range(8) for f in range(8)])
    ck = rotate_corner_order(c, k)
    pc = apply_h(np.linalg.inv(H_true), apply_h(h_from_corners(ck), ctr))
    r["center_err_sq"] = float(np.linalg.norm(pc - ctr, axis=1).mean())
    r["center_err_sq_max"] = float(np.linalg.norm(pc - ctr, axis=1).max())
    r.update(
        err_px=float(e_px.max()),
        err_px_mean=float(e_px.mean()),
        err_sq=float(e_sq.max()),
        rot90_wrong=bool(k % 2 == 1),
        flipped=bool(k == 2),
        corners=c.tolist(),
    )
    return r


def summarize(rows, tol_sq):
    ok = [r for r in rows if np.isfinite(r["err_px"])]

    def blk(sel, label):
        if not sel:
            return f"| {label} | 0 | | | | | | |"
        ep = np.array([r["err_px"] for r in sel])
        es = np.array([r["err_sq"] for r in sel])
        good = (es <= tol_sq) & np.array([not r.get("rot90_wrong") for r in sel])
        ec = np.array([r["center_err_sq"] for r in sel])
        return (
            f"| {label} | {len(sel)} | {np.mean(good):.1%} | {np.median(ep):.1f} | {np.percentile(ep, 90):.1f} | "
            f"{np.median(es):.3f} | {np.median(ec):.3f} | {np.mean([r['ok'] for r in sel]):.1%} |"
        )

    L = [
        f"Success = max corner error <= {tol_sq} squares on the board plane, grid not 90 deg off. px = full-res (3072).",
        "",
        "| subset | n | success | max-corner err px median | p90 | max-corner err squares median | square-centre err squares median | detector says ok |",
        "|---|---|---|---|---|---|---|---|",
        blk(rows, "all"),
    ]
    for lo, hi in ((0, 8), (8, 20), (20, 33)):
        L.append(blk([r for r in rows if lo <= r["n_pieces"] < hi], f"pieces {lo}-{hi - 1}"))
    L.append(blk([r for r in rows if r["ok"]], "detector says ok"))
    L.append(blk([r for r in rows if not r["ok"]], "detector says not ok"))
    n_none = sum(1 for r in rows if not np.isfinite(r["err_px"]))
    n90 = sum(1 for r in ok if r["rot90_wrong"])
    L += [
        "",
        f"no board found: {n_none}/{len(rows)}; grid 90 deg off: {n90}/{len(rows)}; "
        f"median time {np.median([r['sec'] for r in rows]):.2f} s/image",
    ]
    return "\n".join(L)


def save_vis(root, out, rows, side, n=8):
    from chessred import ChessReD

    ds = ChessReD(root)
    os.makedirs(os.path.join(out, "examples"), exist_ok=True)
    fin = sorted([r for r in rows if np.isfinite(r["err_px"])], key=lambda r: r["err_px"])
    picks = {
        "best": fin[:2],
        "median": fin[len(fin) // 2 - 1 : len(fin) // 2 + 1],
        "worst": fin[-n // 2 :] + [r for r in rows if not np.isfinite(r["err_px"])][:2],
    }
    for tag, sel in picks.items():
        for r in sel:
            img = cv2.imread(ds.image_path(r["id"]))
            s = 1000 / max(img.shape[:2])
            img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
            ct = ds.oriented_corners(r["id"]) * s
            cv2.polylines(img, [np.round(ct).astype(np.int32)], True, (0, 255, 0), 2, cv2.LINE_AA)
            if "corners" in r:
                cd = np.array(r["corners"]) * s
                H = h_from_corners(cd)
                for i in range(9):  # draw the detected 8x8 grid
                    for a, b in (([i, 0], [i, 8]), ([0, i], [8, i])):
                        p = apply_h(H, [a, b]).astype(np.int32)
                        cv2.line(img, tuple(p[0]), tuple(p[1]), (0, 0, 255), 1, cv2.LINE_AA)
            cv2.putText(
                img,
                f"id {r['id']} err {r['err_px']:.1f}px ({r['err_sq']:.2f} sq) {r['method']}",
                (10, 30),
                0,
                0.8,
                (255, 255, 255),
                3,
                cv2.LINE_AA,
            )
            cv2.putText(
                img,
                f"id {r['id']} err {r['err_px']:.1f}px ({r['err_sq']:.2f} sq) {r['method']}",
                (10, 30),
                0,
                0.8,
                (0, 0, 0),
                1,
                cv2.LINE_AA,
            )
            cv2.imwrite(
                os.path.join(out, "examples", f"{tag}_{r['id']}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 85]
            )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="../../data/chessred")
    ap.add_argument("--out", default="../../results/board_chessred2k")
    ap.add_argument("--side", type=int, default=1280, help="detector input size (longest side, px)")
    ap.add_argument("--n", type=int, default=0, help="0 = all annotated images")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--tol_sq", type=float, default=0.1)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    _init(a.root)
    ids = sorted(_DS.corners)
    if a.n:
        ids = list(np.random.default_rng(0).choice(ids, a.n, replace=False))
    t0 = time.time()
    rows = []
    with Pool(a.workers, initializer=_init, initargs=(a.root,)) as pool:
        for i, r in enumerate(pool.imap_unordered(run_one, [(i, a.side) for i in ids], chunksize=4)):
            rows.append(r)
            if (i + 1) % 100 == 0:
                print(f"{i + 1}/{len(ids)}  {time.time() - t0:.0f}s", flush=True)
    rows.sort(key=lambda r: r["id"])
    Path(os.path.join(a.out, "rows.json")).write_text(json.dumps(rows))
    md = summarize(rows, a.tol_sq)
    Path(os.path.join(a.out, "summary.md")).write_text(f"args: {vars(a)}\n\n{md}\n")
    print(md)
    save_vis(a.root, a.out, rows, a.side)
