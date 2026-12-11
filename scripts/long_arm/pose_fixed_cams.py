#!/usr/bin/env python3
"""Pose the fixed cameras (overhead C920, side `diagonal`) in the ARM's frame from one photo of the EMPTY board (2026-12-03, long arm).

calib/extrinsics_overhead.json dates from 2026-11-21 (stock rig, base on its riser pads); since then the base and the board moved, so every
camera feature (relocate, the board reader, the image-difference check) projected into the wrong place. The board model
(calib/board_model_long.json: teleop touches + the wrist-camera correction) already gives the 7 x 7 inner lattice corners in the arm's frame,
so each camera's pose is one PnP: cv2.findChessboardCornersSB finds the inner corners, the 8 ways to number them (4 rotations x transpose)
are each solved, and the one that both reprojects well and puts the dark squares where a1's colour says they are wins. Frames are the rig's
UNDISTORTED frames (cameras.Undistort), so the written model is K = newK, dist = 0: what open_rig(cfg) serves.

  scripts/long_arm/ik_py.sh scripts/long_arm/pose_fixed_cams.py [--frames DIR] [--out calib/extrinsics_long.json] [--write]
--frames DIR: use DIR/overhead.jpg + DIR/diagonal.jpg (undistorted, as grabbed by the rig) instead of grabbing. Overlays go to DIR (or
runs/camera_pose_<time>/): the model lattice reprojected (green), detected corners (red), the board outline at piece height (yellow).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
from real import paths  # noqa: E402,F401
from real.boardlayout import load_model  # noqa: E402
from real.cameras import CvCamera, Undistort  # noqa: E402
from real.config import Config  # noqa: E402
from real.wrist_board import board_point  # noqa: E402

VIEWS = ("overhead", "diagonal")


def grab(cfg, view, n=8):
    from real.white_balance import load
    src = {"overhead": cfg.cam_overhead, "diagonal": cfg.cam_diagonal}[view]
    und = Undistort(Path(cfg.intrinsics_dir) / f"camera_intrinsics_{view}.json")
    cam = CvCamera(src, cfg.cam_size, undistort=und, view=view, colour=load(cfg))
    time.sleep(1.5)
    fr = []
    for _ in range(n):                                   # average a few frames: less sensor noise on the corners
        fr.append(cam.latest().astype(np.float32))
        time.sleep(0.07)
    cam.close()
    return cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR), und.newK


def orderings():
    """The 8 ways a 7 x 7 detection can be numbered: (f, r) in 1..7 for detection index k (row-major i, j)."""
    out = []
    for flip in (False, True):
        for rot in range(4):
            m = []
            for k in range(49):
                i, j = divmod(k, 7)
                if flip:
                    i, j = j, i
                for _ in range(rot):
                    i, j = j, 6 - i
                m.append((j + 1, i + 1))
            out.append(m)
    return out


def colour_score(gray, K, rv, tv, bm):
    """+1 per square whose image brightness agrees with chess colours (a1 dark), -1 per disagreement, over the 36 inner squares."""
    s = 0
    for f in range(1, 7):
        for r in range(1, 7):
            P = board_point(bm, f + 0.5, r + 0.5) * 1000.0
            uv = cv2.projectPoints(P.reshape(1, 1, 3), rv, tv, K, None)[0].ravel()
            x, y = int(round(uv[0])), int(round(uv[1]))
            if not (3 <= x < gray.shape[1] - 3 and 3 <= y < gray.shape[0] - 3):
                continue
            v = float(gray[y - 3:y + 4, x - 3:x + 4].mean())
            dark = (f + r) % 2 == 0                      # a1 = (0, 0) dark
            nb = []
            for df, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                Q = board_point(bm, f + 0.5 + df, r + 0.5 + dr) * 1000.0
                u2 = cv2.projectPoints(Q.reshape(1, 1, 3), rv, tv, K, None)[0].ravel()
                x2, y2 = int(round(u2[0])), int(round(u2[1]))
                if 3 <= x2 < gray.shape[1] - 3 and 3 <= y2 < gray.shape[0] - 3:
                    nb.append(float(gray[y2 - 3:y2 + 4, x2 - 3:x2 + 4].mean()))
            if nb:
                s += 1 if ((v < np.mean(nb)) == dark) else -1
    return s


def solve(img, K, bm, view):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, (7, 7), flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok:
        big = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        ok, corners = cv2.findChessboardCornersSB(big, (7, 7), flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if ok:
            corners = (corners + 0.5) / 2 - 0.5
    if not ok:
        return None, f"{view}: no 7x7 inner-corner pattern found"
    uv = corners.reshape(-1, 2).astype(np.float64)
    best = None
    for m in orderings():
        obj = np.array([board_point(bm, f, r) * 1000.0 for f, r in m])
        okp, rv, tv = cv2.solvePnP(obj, uv, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not okp:
            continue
        rv, tv = cv2.solvePnPRefineLM(obj, uv, K, None, rv, tv)
        pr = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
        rms = float(np.sqrt(((pr - uv) ** 2).sum(1).mean()))
        cs = colour_score(gray, K, rv, tv, bm)
        key = (rms > 3.0, -cs, rms)                      # a real (non-mirrored) numbering reprojects to ~1 px; colours pick the rotation
        if best is None or key < best[0]:
            best = (key, rv, tv, rms, cs, obj, uv)
    _, rv, tv, rms, cs, obj, uv = best
    R, _ = cv2.Rodrigues(rv)
    T_rc = np.eye(4)
    T_rc[:3, :3], T_rc[:3, 3] = R.T, (-R.T @ tv).ravel()
    return dict(rv=rv, tv=tv, T_rc=T_rc, rms=rms, colour=cs, obj=obj, uv=uv, gray=gray), None


def refine_from_guess(img, K, bm, T_rc0, iters=4, win=7):
    """When the full pattern is not visible (the arm stands in front of part of the board): start from a guessed pose, project the
    49 inner corners, refine each one that is visible with cornerSubPix (kept only if it is a chessboard saddle), PnP on those, repeat."""
    from real.wrist_board import is_saddle
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    R = T_rc0[:3, :3].T
    rv, tv = cv2.Rodrigues(R)[0], (-R @ T_rc0[:3, 3]).reshape(3, 1)
    idx = [(f, r) for f in range(1, 8) for r in range(1, 8)]
    obj_all = np.array([board_point(bm, f, r) * 1000.0 for f, r in idx])
    keep = []
    for it in range(iters):
        pr = cv2.projectPoints(obj_all, rv, tv, K, None)[0].reshape(-1, 2)
        found, obj = [], []
        for k, uv in enumerate(pr):
            if not (win + 2 <= uv[0] < gray.shape[1] - win - 2 and win + 2 <= uv[1] < gray.shape[0] - win - 2):
                continue
            c = cv2.cornerSubPix(gray, uv.reshape(1, 1, 2).astype(np.float32), (win, win), (-1, -1),
                                 (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01)).reshape(2)
            if np.linalg.norm(c - uv) < win and is_saddle(gray, c, half=5):
                found.append(c)
                obj.append(obj_all[k])
        if len(found) < 8:
            return None, f"only {len(found)} corners near the guessed pose"
        found, obj = np.array(found, np.float64), np.array(obj)
        ok, rv, tv = cv2.solvePnP(obj, found, K, None, rv, tv, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        rv, tv = cv2.solvePnPRefineLM(obj, found, K, None, rv, tv)
        keep = (found, obj)
    found, obj = keep
    pr = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
    rms = float(np.sqrt(((pr - found) ** 2).sum(1).mean()))
    R, _ = cv2.Rodrigues(rv)
    T_rc = np.eye(4)
    T_rc[:3, :3], T_rc[:3, 3] = R.T, (-R.T @ tv).ravel()
    return dict(rv=rv, tv=tv, T_rc=T_rc, rms=rms, colour=colour_score(gray, K, rv, tv, bm), obj=obj, uv=found, gray=gray), None


def solve_partial(img, K, bm, prior_mm=None):
    """The arm hides part of the board: find the biggest sub-grid cv2.findChessboardCornersSB can see, then try every way it can sit
    on the 7 x 7 lattice (8 numberings x every offset that keeps it inside): PnP on each, project all 49 corners and count the
    real X-corners there (cornerSubPix + saddle check); the most X-corners (then the colours) wins, and refine_from_guess polishes it."""
    from real.wrist_board import is_saddle
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    fl = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_LARGER
    grid = None
    for ps in ((7, 6), (6, 7), (7, 5), (5, 7), (6, 6), (6, 5), (5, 6), (5, 5), (5, 4), (4, 5), (4, 4)):
        ok, c, meta = cv2.findChessboardCornersSBWithMeta(gray, ps, fl)
        if ok:
            n_r, n_c = meta.shape
            if len(c) == n_r * n_c and (grid is None or len(c) > grid[0].size // 2):
                grid = (c.reshape(n_r, n_c, 2).astype(np.float64), n_r, n_c)
            if grid is not None and grid[1] * grid[2] >= 24:
                break
    if grid is None:
        return None, "no sub-grid either"
    uvg, n_r, n_c = grid
    obj_all = {(f, r): board_point(bm, f, r) * 1000.0 for f in range(1, 8) for r in range(1, 8)}
    cands = []
    for tr in (False, True):
        for sf in (1, -1):
            for sr in (1, -1):
                for of in range(-7, 8):
                    for orr in range(-7, 8):
                        m = {}
                        for i in range(n_r):
                            for j in range(n_c):
                                a, b = (j, i) if not tr else (i, j)
                                f, r = of + sf * a, orr + sr * b
                                if not (1 <= f <= 7 and 1 <= r <= 7):
                                    m = None
                                    break
                                m[(f, r)] = uvg[i, j]
                            if m is None:
                                break
                        if not m:
                            continue
                        obj = np.array([obj_all[k] for k in m])
                        uv = np.array(list(m.values()))
                        okp, rv, tv = cv2.solvePnP(obj, uv, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
                        if not okp:
                            continue
                        pr = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
                        if float(np.sqrt(((pr - uv) ** 2).sum(1).mean())) > 3.0:
                            continue                     # mirrored numbering
                        if (-cv2.Rodrigues(rv)[0].T @ tv).ravel()[2] < 100:
                            continue                     # camera below the board
                        R0, _ = cv2.Rodrigues(rv)
                        T0 = np.eye(4)
                        T0[:3, :3], T0[:3, 3] = R0.T, (-R0.T @ tv).ravel()
                        sol, err = refine_from_guess(img, K, bm, T0)
                        if err:
                            continue
                        key = (len(sol["uv"]), sol["colour"], -sol["rms"])
                        cands.append((key, sol))
    if not cands:
        return None, "no consistent placement of the sub-grid"
    cands.sort(key=lambda c: c[0], reverse=True)
    for key, sol in cands[:4]:
        a1 = cv2.projectPoints((board_point(bm, 0.5, 0.5) * 1000.0).reshape(1, 1, 3), sol["rv"], sol["tv"], K, None)[0].ravel()
        print(f"  sub-grid {n_r}x{n_c} placement: {key[0]} corners, colour {key[1]:+d}, rms {-key[2]:.2f} px, camera "
              f"{np.round(sol['T_rc'][:3, 3]).tolist()} mm, a1 at px {np.round(a1).tolist()}")
    top = [c for c in cands if c[0][:2] == cands[0][0][:2]]
    if prior_mm is not None and len(top) > 1:
        # a square lattice seen through a partial grid is the same at 180 deg (corners AND colours agree): the camera does
        # not jump across the board between sessions, so the placement nearest its previous position wins
        top.sort(key=lambda c: np.linalg.norm(c[1]["T_rc"][:3, 3] - prior_mm))
        d = [np.linalg.norm(c[1]["T_rc"][:3, 3] - prior_mm) for c in top]
        print(f"  {len(top)} placements tie; the previous camera position picks the one {d[0]:.0f} mm from it (next {d[1]:.0f} mm)")
    return top[0][1], None


def overlay(img, K, sol, bm, out):
    vis = img.copy()
    for (u, v) in sol["uv"]:
        cv2.circle(vis, (int(round(u)), int(round(v))), 4, (0, 0, 255), 1)
    pr = cv2.projectPoints(sol["obj"], sol["rv"], sol["tv"], K, None)[0].reshape(-1, 2)
    for (u, v) in pr:
        cv2.drawMarker(vis, (int(round(u)), int(round(v))), (0, 255, 0), cv2.MARKER_CROSS, 8, 1)
    for z in (0.0, 53.0):                                # the playing area on the board and at king height
        ring = [board_point(bm, f, r) * 1000.0 + [0, 0, z] for f, r in ((0, 0), (8, 0), (8, 8), (0, 8))]
        p = cv2.projectPoints(np.array(ring), sol["rv"], sol["tv"], K, None)[0].reshape(-1, 2).astype(int)
        cv2.polylines(vis, [p], True, (0, 255, 255) if z else (255, 200, 0), 1)
    a1 = cv2.projectPoints((board_point(bm, 0.5, 0.5) * 1000.0).reshape(1, 1, 3), sol["rv"], sol["tv"], K, None)[0].ravel()
    cv2.putText(vis, "a1", (int(a1[0]) - 8, int(a1[1]) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    cv2.imwrite(str(out), vis)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(ROOT / "calib" / "ik_real_long.json"))
    ap.add_argument("--frames", default=None)
    ap.add_argument("--out", default=str(ROOT / "calib" / "extrinsics_long.json"))
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    cfg = Config.load(a.config)
    bm = load_model(cfg.board_model)
    od = Path(a.frames) if a.frames else ROOT / "runs" / time.strftime("camera_pose_%Y%m%d_%H%M%S")
    od.mkdir(parents=True, exist_ok=True)
    old = {c["name"]: c for c in json.loads(Path(cfg.extrinsics_overhead).read_text())}
    cams, report = [], {}
    for view in ("diagonal", "overhead"):              # the side camera first: its motion seeds the overhead when the arm hides corners
        und = Undistort(Path(cfg.intrinsics_dir) / f"camera_intrinsics_{view}.json")
        if a.frames:
            img = cv2.imread(str(od / f"{view}.jpg"))
        else:
            img, _ = grab(cfg, view)
            cv2.imwrite(str(od / f"{view}.jpg"), img)
        K = und.newK
        sol, err = solve(img, K, bm, view)
        if err and view in old and "diagonal" in report and "T_rc_new" in report["diagonal"]:
            # the arm's base moved since the old poses; if the side camera stayed put, old-arm -> new-arm frame is
            # T_new(side) . T_old(side)^-1, which carries the old overhead pose into the new frame as the starting guess
            M = np.asarray(report["diagonal"].pop("T_rc_new")) @ np.linalg.inv(np.asarray(old["diagonal"]["T_rc"]))
            guess = M @ np.asarray(old[view]["T_rc"])
            print(f"{view}: {err}; refining from the 2026-11-21 pose carried by the side camera's motion")
            sol, err = refine_from_guess(img, K, bm, guess)
        if err:
            print(f"{view}: {err}; trying a partial grid")
            sol, err = solve_partial(img, K, bm, np.asarray(old[view]["T_rc"])[:3, 3] if view in old else None)
        if err:
            print(err)
            report[view] = {"error": err}
            continue
        overlay(img, K, sol, bm, od / f"{view}_pose.jpg")
        c = sol["T_rc"][:3, 3]
        oc = np.asarray(old[view]["T_rc"])[:3, 3] if view in old else None
        print(f"{view}: reprojection {sol['rms']:.2f} px over {len(sol['uv'])} corners, colour check {sol['colour']:+d}/36, camera at "
              f"{np.round(c, 1).tolist()} mm (arm frame){'' if oc is None else f'; 2026-11-21 pose put it at {np.round(oc, 1).tolist()}'}")
        report[view] = {"rms_px": round(sol["rms"], 3), "colour_score": sol["colour"], "camera_mm": np.round(c, 1).tolist(),
                        "corners": int(len(sol["uv"])), "T_rc_new": sol["T_rc"].tolist()}
        cams.append({"name": view, "K": K.tolist(), "dist": [0.0] * 5, "T_rc": sol["T_rc"].tolist(),
                     "sigma_px": max(1.0, round(sol["rms"], 2)),
                     "_source": f"scripts/long_arm/pose_fixed_cams.py {time.strftime('%Y-%m-%d %H:%M')}: PnP on the 49 inner corners of the "
                                f"empty board, board model {cfg.board_model}; frames {od}; undistorted frames (K = newK, dist 0)"})
    for v in report.values():
        v.pop("T_rc_new", None)
    (od / "pose_report.json").write_text(json.dumps(report, indent=1))
    if a.write and len(cams) == len(VIEWS):
        Path(a.out).write_text(json.dumps(cams, indent=1) + "\n")
        print(f"WROTE {a.out}: point the config's extrinsics_overhead at it")
    elif a.write:
        print("not written: a view failed")
    print(f"overlays in {od}")


if __name__ == "__main__":
    main()
