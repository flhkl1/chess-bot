"""Moved-board evaluation.

mode=synth : true board motion rendered with a physical camera (exact ground truth).
mode=fake  : "fake board movement" on a real image with known corners: warp the whole image as if the
             table plane moved, so the new ground-truth corners are known. Use it on Kripner's frames.

For each trial we compare:
  fixed  : assume the board never moved (corners = nominal), i.e. what a fixed-board system does
  track  : refine from the nominal pose only (no global search)
  detect : full detector (track, falling back to global search)
Errors are reported in image px and in board-plane mm (using the true homography and square size).

Example:
  python eval_moved_board.py --mode synth --n 300 --out ../../results/board_synth
  python eval_moved_board.py --mode fake --image frame.png --corners "x,y;x,y;x,y;x,y" --n 200
"""

import argparse
import json
import os
import time

import cv2
import detect
import numpy as np
import synth
from geometry import OUTER, apply_h, h_from_corners


def plane_err_mm(H_true, corners_pred, sq_mm):
    """Distance on the board plane between predicted and true corners (mm)."""
    p = apply_h(np.linalg.inv(H_true), corners_pred)
    return np.linalg.norm(p - OUTER, axis=1) * sq_mm


def fake_move(img, corners, rng, max_shift_sq=1.5, max_yaw=30.0):
    """Move the table plane under the camera: board coords transform T (yaw about centre + shift),
    image transform M = H T^-1 H^-1 ... applied to the whole image. Exact for everything on the plane."""
    H = h_from_corners(corners)
    a = np.deg2rad(rng.uniform(-max_yaw, max_yaw))
    d = rng.uniform(-max_shift_sq, max_shift_sq, 2)
    c = np.array([4.0, 4.0])
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    T = np.eye(3)
    T[:2, :2] = R
    T[:2, 2] = c + d - R @ c  # board point -> moved board point
    M = H @ T @ np.linalg.inv(H)  # old image -> new image
    h, w = img.shape[:2]
    fill = tuple(
        int(v) for v in np.median(img.reshape(-1, img.shape[-1]), 0)
    )  # plain fill: reflection would paste fake checkerboards
    out = cv2.warpPerspective(img, M, (w, h), borderMode=cv2.BORDER_CONSTANT, borderValue=fill)
    new_corners = apply_h(M, corners)
    return out, new_corners, {"yaw": float(np.rad2deg(a)), "shift_sq": d.tolist()}


def run_synth(args, rng):
    cam = synth.Camera(back_mm=args.cam_back, height_mm=args.cam_height)
    _, g0 = synth.render(rng, cam=cam, sq_mm=args.sq_mm)
    H0, c0 = g0["H"], g0["corners"]
    rows = []
    for i in range(args.n):
        occ_kind = ["empty", "start", "mid"][i % 3]
        occ = {
            "empty": {},
            "start": synth.start_occupancy(),
            "mid": synth.random_occupancy(rng, int(rng.integers(8, 25))),
        }[occ_kind]
        tx, ty = rng.uniform(-args.max_shift_mm, args.max_shift_mm, 2)
        yaw = rng.uniform(-args.max_yaw, args.max_yaw)
        img, g = synth.render(rng, cam=cam, sq_mm=args.sq_mm, tx=tx, ty=ty, yaw=yaw, occupancy=occ)
        rows.append(
            evaluate_one(
                img,
                g["H"],
                g["corners"],
                H0,
                c0,
                args.sq_mm,
                {"occ": occ_kind, "tx": tx, "ty": ty, "yaw": yaw, "move_mm": float(np.hypot(tx, ty))},
            )
        )
        if i < args.save_examples:
            save_example(args.out, i, img, g["corners"], rows[-1])
    return rows


def run_fake(args, rng):
    img0 = cv2.imread(args.image)
    c0 = np.array([[float(v) for v in p.split(",")] for p in args.corners.split(";")])
    H0 = h_from_corners(c0)
    rows = []
    for i in range(args.n):
        img, ct, meta = fake_move(img0, c0, rng, args.max_shift_mm / args.sq_mm, args.max_yaw)
        meta["move_mm"] = float(np.hypot(*meta["shift_sq"]) * args.sq_mm)
        rows.append(evaluate_one(img, h_from_corners(ct), ct, H0, c0, args.sq_mm, meta))
        if i < args.save_examples:
            save_example(args.out, i, img, ct, rows[-1])
    return rows


def evaluate_one(img, H_true, c_true, H0, c0, sq_mm, meta):
    r = dict(meta)
    r["fixed_px"] = float(np.linalg.norm(c0 - c_true, axis=1).max())
    r["fixed_mm"] = float(plane_err_mm(H_true, c0, sq_mm).max())
    t = time.time()
    Ht, st = detect.track(img, H0)
    r["track_ok"] = bool(st >= 15)
    ct = detect.resolve_180(apply_h(Ht, OUTER), c0)
    r["track_px"] = float(np.linalg.norm(ct - c_true, axis=1).max())
    r["track_mm"] = float(plane_err_mm(H_true, ct, sq_mm).max())
    d = detect.detect(img, H_prior=H0)
    r["detect_s"] = time.time() - t
    r["detect_ok"] = bool(d["ok"])
    r["method"] = d["method"]
    r["score"] = d["score"]
    if d["corners"] is not None:
        r["detect_px"] = float(np.linalg.norm(d["corners"] - c_true, axis=1).max())
        r["detect_mm"] = float(plane_err_mm(H_true, d["corners"], sq_mm).max())
    else:
        r["detect_px"] = r["detect_mm"] = float("inf")
    return r


def save_example(out, i, img, c_true, row):
    vis = img.copy()
    cv2.polylines(vis, [np.round(c_true).astype(np.int32)], True, (0, 255, 0), 1, cv2.LINE_AA)
    cv2.putText(
        vis,
        f"yaw {row['yaw']:.0f} move {row['move_mm']:.0f}mm det {row['detect_mm']:.1f}mm {row['method']}",
        (8, 20),
        0,
        0.5,
        (0, 0, 255),
        1,
        cv2.LINE_AA,
    )
    os.makedirs(os.path.join(out, "examples"), exist_ok=True)
    cv2.imwrite(os.path.join(out, "examples", f"{i:03d}.jpg"), vis)


def summarize(rows, tol_mm):
    def block(sel, label):
        if not sel:
            return f"| {label} | 0 | | | | | |"
        f = np.array([r["fixed_mm"] for r in sel])
        t = np.array([r["track_mm"] for r in sel])
        d = np.array([r["detect_mm"] for r in sel])
        dp = np.array([r["detect_px"] for r in sel])
        return (
            f"| {label} | {len(sel)} | {np.mean(f <= tol_mm):.0%} | {np.mean(t <= tol_mm):.0%} | "
            f"{np.mean(d <= tol_mm):.0%} | {np.median(d):.2f} / {np.percentile(d, 95):.2f} | "
            f"{np.median(dp):.2f} |"
        )

    lines = [
        f"Success = max corner error on the board plane <= {tol_mm} mm.",
        "",
        "| subset | n | fixed-board ok | track-only ok | detect ok | detect err mm (median / p95) | detect err px (median) |",
        "|---|---|---|---|---|---|---|",
        block(rows, "all"),
    ]
    for occ in ("empty", "start", "mid"):
        lines.append(block([r for r in rows if r.get("occ") == occ], f"pieces: {occ}"))
    for lo, hi in ((0, 10), (10, 20), (20, 30), (30, 45), (45, 90)):
        lines.append(block([r for r in rows if lo <= abs(r["yaw"]) < hi], f"|yaw| {lo}-{hi} deg"))
    for lo, hi in ((0, 20), (20, 50), (50, 100), (100, 1e9)):
        lines.append(block([r for r in rows if lo <= r["move_mm"] < hi], f"shift {lo}-{hi:.0f} mm"))
    return "\n".join(lines)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="synth", choices=["synth", "fake"])
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--sq_mm", type=float, default=35.0, help="square size; set to your board's")
    ap.add_argument("--max_shift_mm", type=float, default=100.0)
    ap.add_argument("--max_yaw", type=float, default=45.0)
    ap.add_argument("--cam_back", type=float, default=150.0, help="synth: camera tilt (0 = top-down)")
    ap.add_argument("--cam_height", type=float, default=650.0)
    ap.add_argument("--tol_mm", type=float, default=3.0)
    ap.add_argument("--image")
    ap.add_argument("--corners")
    ap.add_argument("--save_examples", type=int, default=12)
    ap.add_argument("--out", default="results/board_eval")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    rows = run_synth(args, rng) if args.mode == "synth" else run_fake(args, rng)
    with open(os.path.join(args.out, "rows.json"), "w") as fh:
        json.dump(rows, fh, indent=1)
    md = summarize(rows, args.tol_mm)
    with open(os.path.join(args.out, "summary.md"), "w") as fh:
        fh.write(f"args: {vars(args)}\n\n{md}\n")
    print(md)
