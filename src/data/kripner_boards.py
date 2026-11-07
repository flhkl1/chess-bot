"""Per-episode clean board images and board poses for Kripner's datasets.

The board is static within an episode and the arm moves, so a per-pixel median over ~21 frames removes
the arm. Steps are resumable (skip finished episodes) and stop after --budget seconds, so they fit
short sandbox calls. Rerun the same command until it reports "done".

  python kripner_boards.py medians data/kripner_king --out data/kripner_king_medians
  python kripner_boards.py detect  data/kripner_king_medians [--calib results/kripner_calib/overhead.json]
  python kripner_boards.py calib   data/kripner_king_medians   (lens model from the detected grids)
"""

import argparse
import glob
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "board"))
import detect
from geometry import INNER, apply_h, corners_from_h, h_from_corners, rotate_corner_order
from lerobot_ds import LeRobotDataset

A1_HINT = (1280, 0)  # Kripner's overhead view: a1 is the top-right corner of the board


def orient(c, hint=A1_HINT):
    k = min(range(4), key=lambda k: np.linalg.norm(rotate_corner_order(c, k)[0] - np.array(hint)))
    return rotate_corner_order(c, k)


def medians(ds_path, out, key="observation.images.overhead", n=21, budget=160):
    ds = LeRobotDataset(ds_path)
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    done = 0
    eps = [e["episode_index"] for e in ds.episodes]
    for ep in eps:
        p = os.path.join(out, f"ep{ep:03d}.jpg")
        if os.path.exists(p):
            continue
        if time.time() - t0 > budget:
            print(f"budget reached; {done} new this call; rerun to continue")
            return False
        L = len(ds.episode_rows(ep))
        fr = ds.frames(key, ep, frame_indices=np.linspace(0, L - 1, n).astype(int))
        med = np.median(np.stack([fr[i] for i in sorted(fr)]), axis=0).astype(np.uint8)[..., ::-1]
        cv2.imwrite(p, med, [cv2.IMWRITE_JPEG_QUALITY, 95])
        done += 1
    print(f"done: {len(eps)} episodes")
    return True


def load_calib(path):
    if not path:
        return None
    c = json.loads(Path(path).read_text())
    K, D, size = np.array(c["K"]), np.array(c["dist"]), tuple(c["image_size"])
    newK = np.array(c.get("newK", c["K"]))
    m1, m2 = cv2.initUndistortRectifyMap(K, D, None, newK, size, cv2.CV_32FC1)
    return {"K": K, "D": D, "newK": newK, "maps": (m1, m2)}


def detect_all(med_dir, out_json=None, calib=None, budget=160):
    out_json = out_json or os.path.join(med_dir, "poses.json" if not calib else "poses_undist.json")
    res = json.loads(Path(out_json).read_text()) if os.path.exists(out_json) else {}
    cal = load_calib(calib)
    t0 = time.time()
    files = sorted(glob.glob(os.path.join(med_dir, "ep*.jpg")))
    for f in files:
        ep = os.path.basename(f)[2:5]
        if ep in res:
            continue
        if time.time() - t0 > budget:
            Path(out_json).write_text(json.dumps(res, indent=0))
            print(f"budget reached ({len(res)}/{len(files)}); rerun")
            return False
        img = cv2.imread(f)
        if cal:
            img = cv2.remap(img, *cal["maps"], cv2.INTER_LINEAR)
        H, s, pat = detect.global_detect(img)
        if H is None:
            res[ep] = {"ok": False, "score": -999}
            continue
        c = orient(corners_from_h(H))
        Hc = h_from_corners(c)
        Hr, _ = detect.refine(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), Hc, iters=3)
        gf = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
        s = detect.score_h(gf, Hr)
        # sub-pixel inner corners that verified, for lens calibration
        p = apply_h(Hr, INNER)
        sc, mag = detect.saddle_scores(gf, Hr)
        good = (sc > 0.72) & (mag > 12)
        res[ep] = {
            "ok": bool(s >= 40),
            "score": int(s),
            "pattern": list(pat),
            "corners": corners_from_h(Hr).tolist(),
            "inner_px": p[good].tolist(),
            "inner_idx": INNER[good].tolist(),
        }
    Path(out_json).write_text(json.dumps(res, indent=0))
    ok = sum(v["ok"] for v in res.values())
    print(f"done: {len(res)} episodes, {ok} with score >= 40 -> {out_json}")
    return True


def transfer(med_dir, calib, budget=160):
    """Undistorted detection seeded by the distorted-image result: map its outer corners through the lens
    model, then track + small shift search. Much faster than a fresh global search."""
    src = json.loads(Path(med_dir, "poses.json").read_text())
    out_json = os.path.join(med_dir, "poses_undist.json")
    res = json.loads(Path(out_json).read_text()) if os.path.exists(out_json) else {}
    cal = load_calib(calib)
    t0 = time.time()
    for ep, r in sorted(src.items()):
        if ep in res:
            continue
        if time.time() - t0 > budget:
            Path(out_json).write_text(json.dumps(res, indent=0))
            print(f"budget reached ({len(res)}/{len(src)}); rerun")
            return False
        if "corners" not in r:
            res[ep] = {"ok": False, "score": -999}
            continue
        img = cv2.remap(cv2.imread(os.path.join(med_dir, f"ep{ep}.jpg")), *cal["maps"], cv2.INTER_LINEAR)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gf = gray.astype(np.float32)
        # densify: map the 9x9 grid (not just 4 corners) through the lens model, then fit H
        Hd = h_from_corners(np.array(r["corners"]))
        g = np.array([[x, y] for y in range(9) for x in range(9)], np.float64)
        gu = cv2.undistortPoints(
            apply_h(Hd, g).reshape(-1, 1, 2).astype(np.float32), cal["K"], cal["D"], P=cal["newK"]
        ).reshape(-1, 2)
        H0, _ = cv2.findHomography(g, gu, 0)
        Ht, s = detect.track(gray, H0)
        s2, Hs, _ = detect.best_shift(gf, Ht, max_shift=2)
        if s2 > s:
            Ht, _ = detect.refine(gray, Hs, iters=3)
            s = detect.score_h(gf, Ht)
        sc, mag = detect.saddle_scores(gf, Ht)
        good = (sc > 0.72) & (mag > 12)
        res[ep] = {
            "ok": bool(s >= 40),
            "score": int(s),
            "pattern": "transfer",
            "corners": orient(corners_from_h(Ht)).tolist(),
            "inner_px": apply_h(Ht, INNER)[good].tolist(),
            "inner_idx": INNER[good].tolist(),
        }
    Path(out_json).write_text(json.dumps(res, indent=0))
    print(f"done: {sum(v['ok'] for v in res.values())}/{len(res)} ok -> {out_json}")
    return True


def prior_pass(med_dir, calib=None, k=6, min_score=40):
    """Second pass: for episodes the global search missed, start the tracker from the poses of the k
    nearest successful episodes (same recording session -> similar pose) and keep the best."""
    out_json = os.path.join(med_dir, "poses.json" if not calib else "poses_undist.json")
    res = json.loads(Path(out_json).read_text())
    cal = load_calib(calib)
    ok_eps = sorted(int(e) for e, r in res.items() if r.get("score", -999) >= min_score)
    fixed = 0
    for ep, r in sorted(res.items()):
        if r.get("score", -999) >= min_score:
            continue
        img = cv2.imread(os.path.join(med_dir, f"ep{ep}.jpg"))
        if cal:
            img = cv2.remap(img, *cal["maps"], cv2.INTER_LINEAR)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gf = gray.astype(np.float32)
        best = (r.get("score", -999), None)
        for nb in sorted(ok_eps, key=lambda e: abs(e - int(ep)))[:k]:
            H0 = h_from_corners(np.array(res[f"{nb:03d}"]["corners"]))
            Ht, s = detect.track(gray, H0)
            s2, Hs, _ = detect.best_shift(gf, Ht, max_shift=2)
            if s2 > s:
                Ht, _ = detect.refine(gray, Hs, iters=3)
                s = detect.score_h(gf, Ht)
            if s > best[0]:
                best = (s, Ht, nb)
        if best[1] is not None and best[0] >= min_score:
            Ht = best[1]
            sc, mag = detect.saddle_scores(gf, Ht)
            good = (sc > 0.72) & (mag > 12)
            res[ep] = {
                "ok": True,
                "score": int(best[0]),
                "pattern": "prior",
                "prior_ep": best[2],
                "corners": orient(corners_from_h(Ht)).tolist(),
                "inner_px": apply_h(Ht, INNER)[good].tolist(),
                "inner_idx": INNER[good].tolist(),
            }
            fixed += 1
    Path(out_json).write_text(json.dumps(res, indent=0))
    print(f"prior pass recovered {fixed}; now {sum(v.get('ok', False) for v in res.values())}/{len(res)} ok")


def calibrate(med_dir, out, poses_json=None, min_pts=40):
    """Single-camera calibration from the board grids of many episodes (board moved -> many views).
    Square size is arbitrary for intrinsics; we use 1 unit = 1 square."""
    poses = json.loads(Path(poses_json or os.path.join(med_dir, "poses.json")).read_text())
    obj, img = [], []
    for ep, r in sorted(poses.items()):
        if not r.get("ok"):
            continue
        im = cv2.imread(os.path.join(med_dir, f"ep{ep}.jpg"))
        gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        gf = gray.astype(np.float32)
        H = h_from_corners(np.array(r["corners"]))
        p0 = apply_h(H, INNER).astype(np.float32).reshape(-1, 1, 2)
        sq = np.median(np.linalg.norm(apply_h(H, INNER + [1, 0]) - p0.reshape(-1, 2), axis=1))
        win = int(np.clip(0.3 * sq, 3, 12))
        p = p0.copy()
        cv2.cornerSubPix(
            gray, p, (win, win), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 50, 0.005)
        )
        p = p.reshape(-1, 2)
        sc, mag = detect.saddle_scores(gf, H)
        good = (sc > 0.72) & (mag > 12) & (np.linalg.norm(p - p0.reshape(-1, 2), axis=1) < 0.6 * win)
        if good.sum() >= min_pts:
            obj.append(np.hstack([INNER[good], np.zeros((good.sum(), 1))]).astype(np.float32))
            img.append(p[good].astype(np.float32))
    size = cv2.imread(sorted(glob.glob(os.path.join(med_dir, "ep*.jpg")))[0]).shape[1::-1]
    K0 = np.array([[size[0] * 0.6, 0, size[0] / 2], [0, size[0] * 0.6, size[1] / 2], [0, 0, 1]])
    flags = (
        cv2.CALIB_USE_INTRINSIC_GUESS
        | cv2.CALIB_FIX_ASPECT_RATIO
        | cv2.CALIB_ZERO_TANGENT_DIST
        | cv2.CALIB_FIX_K3
    )
    rms, K, D, rv, tv = cv2.calibrateCamera(obj, img, size, K0, None, flags=flags)

    # how much straighter is the grid? per-view homography residual before vs after undistortion
    def h_resid(pts_list, objs):
        r = []
        for o, p in zip(objs, pts_list, strict=True):
            H, _ = cv2.findHomography(o[:, :2], p, 0)
            r.append(np.linalg.norm(apply_h(H, o[:, :2]) - p, axis=1).mean())
        return float(np.mean(r))

    und = [cv2.undistortPoints(p.reshape(-1, 1, 2), K, D, P=K).reshape(-1, 2) for p in img]
    newK, _ = cv2.getOptimalNewCameraMatrix(K, D, size, 0.0)
    rep = {
        "rms_px": float(rms),
        "K": K.tolist(),
        "dist": D.ravel().tolist(),
        "newK": newK.tolist(),
        "image_size": list(size),
        "n_views": len(obj),
        "homography_residual_px_before": h_resid(img, obj),
        "homography_residual_px_after": h_resid(und, obj),
        "note": "estimated from Kripner king-dataset board grids; views share one camera intrinsics",
    }
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    Path(out).write_text(json.dumps(rep, indent=1))
    print(json.dumps({k: v for k, v in rep.items() if k not in ("K", "newK")}, indent=1))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["medians", "detect", "transfer", "prior", "calib"])
    ap.add_argument("path")
    ap.add_argument("--out")
    ap.add_argument("--calib")
    ap.add_argument("--budget", type=float, default=160)
    a = ap.parse_args()
    if a.cmd == "medians":
        medians(a.path, a.out or a.path.rstrip("/") + "_medians", budget=a.budget)
    elif a.cmd == "detect":
        detect_all(a.path, calib=a.calib, budget=a.budget)
    elif a.cmd == "transfer":
        transfer(a.path, a.calib, budget=a.budget)
    elif a.cmd == "prior":
        prior_pass(a.path, calib=a.calib)
    else:
        calibrate(a.path, a.out or "results/kripner_calib/overhead.json")
