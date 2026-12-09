"""B5: board detector on Kripner's real overhead frames (SO-101 king-moves dataset).

There are no hand-labelled corners for these frames, so we measure three things:
  1. real frames: detection rate on raw frames (arm + king in view, raw fisheye), and how stable the
     detection is within an episode (camera and board do not move during a 7-9 s episode).
  2. fake movement: warp a real frame as if the table plane moved (eval_moved_board.fake_move), so the
     true corners are known exactly, then try to recover the board.
  3. crops for the king check: 64 square crops per frame (same format as the ChessReD export), saved so
     the occupancy classifier can test whether the king sits on the square that meta/moves.json says.

The camera moved between recording sessions, so there is no single fixed reference. The 180-degree
ambiguity (a1 vs h8) is resolved with Kripner's setup: rank 1 is on the far side (image top), a1 top-right.

  python eval_kripner.py --root ../../data/kripner_king --out ../../results/board_kripner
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
from crops import square_crops
from eval_moved_board import fake_move
from geometry import OUTER, apply_h, h_from_corners

KEY = "observation.images.overhead"
_DS = None


def _init(root):
    global _DS
    cv2.setNumThreads(1)
    from lerobot_ds import LeRobotDataset

    _DS = LeRobotDataset(root)


def kripner_ref(shape):
    """Rough a1,h1,h8,a8 layout of Kripner's view: rank 1 along the top, a1 top-right. Only used to pick
    between a detection and its 180-degree turn, so it does not need to be accurate."""
    h, w = shape[:2]
    return np.array([[0.55 * w, 0.40 * h], [0.27 * w, 0.40 * h], [0.27 * w, 0.92 * h], [0.55 * w, 0.92 * h]])


def plane_err_sq(H_true, corners_pred):
    p = apply_h(np.linalg.inv(H_true), corners_pred)
    return np.linalg.norm(p - OUTER, axis=1)


def run_episode(args):
    ep, n_frames, n_fake, seed = args
    ds = _DS
    n = len(ds.episode_rows(ep))
    want = sorted(set(np.linspace(0, n - 1, n_frames).round().astype(int).tolist()))
    fr = ds.frames(KEY, ep, frame_indices=want)
    out = {"ep": ep, "n": n, "frames": []}
    crops = {}
    for i in want:
        if i not in fr:
            continue
        img = fr[i][..., ::-1].copy()
        t = time.time()
        d = detect.detect(img, ref_corners=kripner_ref(img.shape))
        rec = {
            "frame": i,
            "ok": bool(d["ok"]),
            "score": float(d["score"]),
            "method": d["method"],
            "sec": time.time() - t,
            "corners": None if d["corners"] is None else d["corners"].tolist(),
        }
        out["frames"].append(rec)
        if d["corners"] is not None:
            c, _ = square_crops(img, d["H"], px_per_sq=48, pad=0.1, up=1.0)
            crops[i] = c[:, :106, :58]
    # episode reference = median of the confident detections (board and camera are static in an episode)
    good = np.array([f["corners"] for f in out["frames"] if f["ok"]])
    if len(good):
        ref = np.median(good, axis=0)
        out["ref"] = ref.tolist()
        for f in out["frames"]:
            if f["corners"] is not None:
                f["dev_px"] = float(np.linalg.norm(np.array(f["corners"]) - ref, axis=1).max())
        # fake movement on the first frame (arm and king in view), ground truth = moved reference
        rng = np.random.default_rng(seed + ep)
        img0 = fr[want[0]][..., ::-1].copy()
        H0 = h_from_corners(ref)
        out["fake"] = []
        for _ in range(n_fake):
            img, ct, meta = fake_move(img0, ref, rng, max_shift_sq=2.5, max_yaw=30.0)
            Ht = h_from_corners(ct)
            t = time.time()
            dp = detect.detect(img, H_prior=H0)  # with last-known pose (tracking)
            t1 = time.time() - t
            dg = detect.detect(img, ref_corners=ct)  # no prior (global search only)
            row = dict(meta, fixed_sq=float(plane_err_sq(Ht, ref).max()), sec_prior=t1)
            for tag, d in (("prior", dp), ("global", dg)):
                row[f"{tag}_ok"] = bool(d["ok"])
                row[f"{tag}_sq"] = (
                    float(plane_err_sq(Ht, d["corners"]).max()) if d["corners"] is not None else float("inf")
                )
                row[f"{tag}_px"] = (
                    float(np.linalg.norm(d["corners"] - ct, axis=1).max())
                    if d["corners"] is not None
                    else float("inf")
                )
                if d["corners"] is not None:
                    ctr = np.array([[f + 0.5, r_ + 0.5] for r_ in range(8) for f in range(8)])
                    pc = apply_h(np.linalg.inv(Ht), apply_h(h_from_corners(d["corners"]), ctr))
                    row[f"{tag}_ctr_sq"] = float(np.linalg.norm(pc - ctr, axis=1).mean())
                else:
                    row[f"{tag}_ctr_sq"] = float("inf")
            out["fake"].append(row)
    return out, crops


def grid_overlay(img, corners, label):
    vis = img.copy()
    if corners is not None:
        H = h_from_corners(np.array(corners))
        for i in range(9):
            for a, b in (([i, 0], [i, 8]), ([0, i], [8, i])):
                p = apply_h(H, [a, b]).astype(np.int32)
                cv2.line(vis, tuple(p[0]), tuple(p[1]), (0, 0, 255), 2, cv2.LINE_AA)
        a1 = apply_h(H, [[0.5, 0.5]])[0].astype(int)
        cv2.putText(vis, "a1", tuple(a1 - [12, -8]), 0, 0.9, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(vis, label, (12, 34), 0, 1.0, (255, 255, 255), 4, cv2.LINE_AA)
    cv2.putText(vis, label, (12, 34), 0, 1.0, (0, 0, 0), 2, cv2.LINE_AA)
    return vis


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="../../data/kripner_king")
    ap.add_argument("--out", default="../../results/board_kripner")
    ap.add_argument("--every", type=int, default=3, help="use every k-th episode")
    ap.add_argument("--frames", type=int, default=5, help="frames per episode, evenly spaced")
    ap.add_argument("--fake", type=int, default=4, help="fake board moves per episode")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    _init(a.root)
    eps = [e["episode_index"] for e in _DS.episodes][:: a.every]
    t0 = time.time()
    res = []
    all_crops = []
    crop_keys = []
    with Pool(a.workers, initializer=_init, initargs=(a.root,)) as pool:
        for k, (r, crops) in enumerate(
            pool.imap_unordered(run_episode, [(e, a.frames, a.fake, a.seed) for e in eps])
        ):
            res.append(r)
            for i, c in crops.items():
                all_crops.append(c)
                crop_keys.append((r["ep"], i, r["n"]))
            if (k + 1) % 10 == 0:
                print(f"{k + 1}/{len(eps)} episodes  {time.time() - t0:.0f}s", flush=True)
    res.sort(key=lambda r: r["ep"])
    Path(os.path.join(a.out, "rows.json")).write_text(json.dumps(res))
    if all_crops:
        np.savez_compressed(os.path.join(a.out, "crops.npz"), X=np.stack(all_crops), keys=np.array(crop_keys))

    # ---- summary ----
    F = [f for r in res for f in r["frames"]]
    dev = np.array([f["dev_px"] for f in F if f.get("ok") and "dev_px" in f])
    fk = [x for r in res for x in r.get("fake", [])]
    L = [
        f"Kripner overhead camera, {len(res)} episodes x {a.frames} frames (raw fisheye 1280x720, arm and king in view).",
        "",
        "## 1. Real frames",
        "",
        f"- confident detection: **{np.mean([f['ok'] for f in F]):.1%}** of {len(F)} frames "
        f"(episodes with >= 1 confident frame: {np.mean([any(f['ok'] for f in r['frames']) for r in res]):.1%})",
        f"- within-episode stability (max corner distance from the episode's median detection, confident frames): "
        f"median **{np.median(dev):.2f} px**, p90 {np.percentile(dev, 90):.2f} px, max {dev.max():.1f} px",
        f"- median time {np.median([f['sec'] for f in F]):.2f} s/frame",
        "",
    ]
    if fk:

        def blk(tag):
            e = np.array([x[f"{tag}_sq"] for x in fk])
            ep_ = np.array([x[f"{tag}_px"] for x in fk])
            ec = np.array([x[f"{tag}_ctr_sq"] for x in fk])
            return (
                f"| {tag} | {len(e)} | {np.mean(e <= 0.1):.1%} | {np.median(ep_):.2f} | {np.percentile(ep_, 90):.1f} | "
                f"{np.median(e):.3f} | {np.median(ec):.3f} | {np.mean(ec <= 0.1):.1%} |"
            )

        fixed = np.array([x["fixed_sq"] for x in fk])
        L += [
            "## 2. Fake board movement on real frames (shift up to 2.5 squares, yaw up to 30 deg)",
            "",
            "Success = max corner error <= 0.1 square on the board plane.",
            "",
            "| method | n | corner success | max-corner err px median | p90 | max-corner err squares median | square-centre err squares median | centres within 0.1 sq |",
            "|---|---|---|---|---|---|---|---|",
            f"| assume board did not move | {len(fixed)} | {np.mean(fixed <= 0.1):.1%} | | | {np.median(fixed):.3f} | | |",
            blk("prior"),
            blk("global"),
            "",
        ]
    md = "\n".join(L)
    Path(os.path.join(a.out, "summary.md")).write_text(md + "\n")
    print(md)

    # ---- contact sheet: first frame of 12 episodes with the detected grid ----
    tiles = []
    for r in res[:: max(1, len(res) // 12)][:12]:
        fr = _DS.frames(KEY, r["ep"], frame_indices=[0])
        if 0 in fr:
            f0 = r["frames"][0]
            lab = f"ep {r['ep']} score {f0['score']:.0f} {'ok' if f0['ok'] else 'LOW'}"
            tiles.append(cv2.resize(grid_overlay(fr[0][..., ::-1].copy(), f0["corners"], lab), (640, 360)))
    while len(tiles) % 3:
        tiles.append(np.zeros_like(tiles[0]))
    sheet = np.vstack([np.hstack(tiles[i : i + 3]) for i in range(0, len(tiles), 3)])
    cv2.imwrite(os.path.join(a.out, "grid_sheet.jpg"), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])
