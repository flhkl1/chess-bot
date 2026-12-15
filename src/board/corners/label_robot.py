"""Corner labels for the robot's own wrist video (data-20261203 hover runs), independent of the corner model.

  python label_robot.py --run RUN_DIR --out OUT --calib calib [--swap_rb yes|no]

RUN_DIR holds the frames picked by select_frames.py (wrist/<frame>.jpg, frames.csv).

Each kept frame: undistorted with the wrist intrinsics, then lattice.find (classical; used here only to make labels, and only where it
locks onto the whole 8x8 block: ok, at least 20 clear squares, a clear lead over the next 8x8 position). Its homography projects the 49
inner corners; a projected corner with an X-corner candidate (lattice.xcorners, sub-pixel) within SNAP px becomes a visible corner AT
THE CANDIDATE (the hinge gap moves the corners beside it about 4 px off the one-plane homography, so the homography alone is not used as the position); a projected
corner with no candidate near it (under the jaws, a cable, a reflection) is IGNORED, never a negative. Frames are written at half size
(640 x 360, like the model's wrist input) with items.jsonl in data.py's format (src "robot_<run>").
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import lattice as LT  # noqa: E402

NBR = ((slice(0, -2), slice(1, -1)), (slice(2, None), slice(1, -1)), (slice(1, -1), slice(0, -2)), (slice(1, -1), slice(2, None)))


def board_check(g, H, jaw):
    """Is the 8x8 window of H (board squares -> px) really the board? Independent of how lattice.find chose it.

    Cell brightness (lattice._cells) on a 14 x 14 block around the window; cells under the jaws or out of the frame do not count. A cell
    "alternates" with a neighbour when they differ the way the parity says by at least 0.4 of the board's contrast.
    outside: cells outside the window that alternate with at least 3 neighbours: the board goes on there, so the window is shifted
             (lattice.find can slide the window onto the table when part of the board is out of the frame).
    bad:     cells inside the window that alternate with fewer than half of their inside neighbours (table, papers): the window covers
             something that is not the board.
    """
    lo, hi = -3, 11
    N = hi - lo
    C = LT._cells(g, H, lo, hi, lo, hi)
    ii, jj = np.meshgrid(np.arange(lo, hi) + 0.5, np.arange(lo, hi) + 0.5, indexing="ij")
    c = cv2.perspectiveTransform(np.stack([ii, jj], -1).reshape(-1, 1, 2).astype(np.float64), H).reshape(N, N, 2)
    xs = np.clip(np.round(c[..., 0]).astype(int), 0, jaw.shape[1] - 1)
    ys = np.clip(np.round(c[..., 1]).astype(int), 0, jaw.shape[0] - 1)
    C = np.where(jaw[ys, xs] > 0, -1.0, C)
    valid = C >= 0
    inside = np.zeros((N, N), bool)
    inside[-lo:-lo + 8, -lo:-lo + 8] = True
    par = (np.add.outer(np.arange(lo, hi), np.arange(lo, hi)) % 2) * 2.0 - 1.0
    Cp, Vp, Ip = np.pad(C, 1), np.pad(valid, 1), np.pad(inside, 1)
    d = np.array([np.where(valid & Vp[sl], par * (C - Cp[sl]), np.nan) for sl in NBR])
    din = np.array([np.where(inside & Ip[sl], d[k], np.nan) for k, sl in enumerate(NBR)])
    v = din[~np.isnan(din)]
    if len(v) < 8:
        return {"ok": False, "outside": -1, "bad": -1}
    sign = 1.0 if np.sum(v) >= 0 else -1.0
    s0 = float(np.median(np.sort(sign * v)[-16:]))
    good = sign * np.nan_to_num(d, nan=-1e9) > 0.4 * s0
    n_valid = (~np.isnan(d)).sum(0)
    out_m = valid & ~inside & (n_valid >= 3) & (good.sum(0) >= 3)
    outside = int(np.sum(out_m))
    gin = sign * np.nan_to_num(din, nan=-1e9) > 0.4 * s0
    n_in = (~np.isnan(din)).sum(0)
    bad_m = valid & inside & (n_in >= 2) & (gin.sum(0) * 2 < n_in)
    bad = int(np.sum(bad_m))
    flag = [[int(i) + lo, int(j) + lo, "outside"] for i, j in zip(*np.nonzero(out_m))] + [[int(i) + lo, int(j) + lo, "bad"] for i, j in zip(*np.nonzero(bad_m))]
    return {"ok": outside <= 1 and bad <= 1, "outside": outside, "bad": bad, "contrast": round(s0, 1), "flag": flag}


def grow_labels(ij, H, cand, snap, shape, frac=0.3):
    """Inner corner k (lattice coords ij[k]) -> its X-corner candidate (sub-pixel, from lattice.xcorners).

    The board is folded at its hinge, so one homography H cannot fit both halves: beside the gap the projection is off by up to about
    a quarter of a square (measured: 8-24 px full size where squares are 50-120 px). So each projection snaps to the nearest candidate
    within frac (0.3) of the local square's shorter side (from H's Jacobian there), and corners still open are predicted again from their
    labelled neighbours (lattice distance at most 3, least-squares affine) and snapped with the same radius, until nothing changes.
    Candidates sit only on X-corners, at least a square apart, so a wrong one is never within 0.3 of a square of a prediction that is
    off by less than 0.7. Corners ON the hinge gap are no X-corners (the gap splits them): no candidate, they stay ignored."""
    proj = cv2.perspectiveTransform(ij.reshape(-1, 1, 2), H).reshape(-1, 2)
    side = np.min([np.linalg.norm(cv2.perspectiveTransform((ij + e).reshape(-1, 1, 2), H).reshape(-1, 2) - proj, axis=1)
                   for e in (np.array([1.0, 0.0]), np.array([0.0, 1.0]))], 0)
    inimg = (proj[:, 0] >= 0) & (proj[:, 0] < shape[1]) & (proj[:, 1] >= 0) & (proj[:, 1] < shape[0])
    lab = {}

    def snap_to(p, rad):
        if not len(cand):
            return None
        dd = np.linalg.norm(cand - p, axis=1)
        j = int(np.argmin(dd))
        return cand[j] if dd[j] <= rad else None

    for k in np.nonzero(inimg)[0]:
        q = snap_to(proj[k], max(snap, frac * side[k]))
        if q is not None:
            lab[k] = q
    for _ in range(8):
        new = {}
        for k in np.nonzero(inimg)[0]:
            if k in lab:
                continue
            nb = [m for m in lab if np.max(np.abs(ij[m] - ij[k])) <= 3]
            if len(nb) < 4 or np.ptp(ij[nb, 0]) == 0 or np.ptp(ij[nb, 1]) == 0:
                continue
            A = np.c_[ij[nb], np.ones(len(nb))]
            X, *_ = np.linalg.lstsq(A, np.array([lab[m] for m in nb]), rcond=None)
            q = snap_to(np.r_[ij[k], 1.0] @ X, max(snap, frac * min(np.linalg.norm(X[0]), np.linalg.norm(X[1]))))
            if q is not None:
                new[k] = q
        if not new:
            break
        lab.update(new)
    return proj, lab


SNAP = 5.0  # px at full size, the least snap radius (grow_labels mostly uses 0.3 of the local square)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--calib", default="calib")
    ap.add_argument("--swap_rb", default="no", help="yes if the video's red and blue are exchanged")
    ap.add_argument("--jaw_mask", default=None, help="jaws.py mask.png (half size): cells under the jaws are not judged")
    a = ap.parse_args()
    d = json.load(open(f"{a.calib}/camera_intrinsics_wrist.json"))
    K, dist = np.array(d["K"], float), np.array(d["dist"], float).ravel()
    run = os.path.basename(os.path.normpath(a.run))
    os.makedirs(f"{a.out}/img", exist_ok=True)
    times = {int(l.split(",")[0]): float(l.split(",")[1]) for l in open(f"{a.run}/frames.csv").read().split()[1:]}
    ij = np.array([[i, j] for i in range(1, 8) for j in range(1, 8)], np.float64)
    items, stats = [], {"frames": 0, "labelled": 0, "why": {}}
    audit = []
    jaw = None
    m1 = m2 = None
    for k in sorted(times):
        fr = cv2.imread(f"{a.run}/wrist/{k:06d}.jpg")
        stats["frames"] += 1
        if a.swap_rb == "yes":
            fr = fr[:, :, ::-1].copy()
        if m1 is None:
            m1, m2 = cv2.initUndistortRectifyMap(K, dist, None, K, fr.shape[1::-1], cv2.CV_32FC1)
        und = cv2.remap(fr, m1, m2, cv2.INTER_LINEAR)
        if jaw is None:
            jaw = np.zeros(und.shape[:2], np.uint8)
            if a.jaw_mask:
                jm = cv2.resize(cv2.imread(a.jaw_mask, 0), und.shape[1::-1], interpolation=cv2.INTER_NEAREST)
                jaw = cv2.dilate((jm > 0).astype(np.uint8), np.ones((15, 15), np.uint8))
        r, sc = LT.find(und), 1.0
        if not r["ok"]:  # squares above 110 px at full size: lattice.links does not link them; try half size
            r2 = LT.find(cv2.resize(und, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
            if r2["ok"]:
                r, sc = r2, 0.5
                r["H"] = np.diag([2.0, 2.0, 1.0]) @ r["H"]
                r["pts"] = np.asarray(r["pts"], float) * 2.0
        why = r.get("why") if not r["ok"] else ("few clear squares" if r["n_clear"] < 20 else "position ambiguous" if r["window_margin"] < 1.0 else None)
        if why:
            stats["why"][why] = stats["why"].get(why, 0) + 1
            continue
        g = cv2.GaussianBlur(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 2.0)
        bc = board_check(g, r["H"], jaw)
        audit.append((k, bc, und, r["H"]))
        if not bc["ok"]:
            stats["why"]["window not on the board"] = stats["why"].get("window not on the board", 0) + 1
            continue
        cand = np.asarray(r["pts"], float)
        proj, lab = grow_labels(ij, np.asarray(r["H"], float), cand, SNAP / sc, und.shape)
        pos, ign = [], []
        for k2, p in enumerate(proj):
            if not (0 <= p[0] < und.shape[1] and 0 <= p[1] < und.shape[0]):
                continue
            (pos if k2 in lab else ign).append(lab[k2] if k2 in lab else p)
        if len(pos) < 12:
            stats["why"]["few confirmed corners"] = stats["why"].get("few confirmed corners", 0) + 1
            continue
        name = f"{run}_{k:06d}.jpg"
        half = cv2.resize(und, (und.shape[1] // 2, und.shape[0] // 2), interpolation=cv2.INTER_AREA)
        cv2.imwrite(f"{a.out}/img/{name}", half, [cv2.IMWRITE_JPEG_QUALITY, 93])
        allp = np.vstack([np.asarray(pos).reshape(-1, 2), np.asarray(ign).reshape(-1, 2)]) / 2
        items.append({"img": os.path.abspath(f"{a.out}/img/{name}"), "kind": "real", "src": f"robot_{run}", "frame": k, "t": times[k], "label_scale": sc, "H": np.asarray(r["H"]).round(6).tolist(), "check": {k: v for k, v in bc.items() if k != "flag"},
                      "pos": (np.asarray(pos) / 2).round(3).tolist(), "ign": (np.asarray(ign).reshape(-1, 2) / 2).round(3).tolist(),
                      "all": allp.round(3).tolist()})
        stats["labelled"] += 1
    with open(f"{a.out}/items.jsonl", "w") as f:
        for it in items:
            f.write(json.dumps(it) + "\n")
    json.dump(stats, open(f"{a.out}/stats.json", "w"), indent=1)
    sheet(audit, f"{a.out}/audit")
    print(json.dumps(stats))


def sheet(audit, out):
    """Pictures of the window check: the chosen 8x8 window (green outline), the cells that went wrong (red: board outside the window,
    orange: not board inside it). rejected_XX.jpg: every rejected frame; accepted_XX.jpg: a spread of accepted ones."""
    os.makedirs(out, exist_ok=True)
    rej = [x for x in audit if not x[1]["ok"]]
    acc = [x for x in audit if x[1]["ok"]]
    acc = [acc[i] for i in np.linspace(0, len(acc) - 1, min(24, len(acc))).astype(int)] if acc else []
    for name, group in (("rejected", rej), ("accepted", acc)):
        tiles = []
        for k, bc, und, H in group:
            im = cv2.resize(und, (und.shape[1] // 2, und.shape[0] // 2), interpolation=cv2.INTER_AREA)
            Hh = np.diag([0.5, 0.5, 1.0]) @ H
            for t in range(9):
                for seg in (np.array([[t, 0], [t, 8]], float), np.array([[0, t], [8, t]], float)):
                    q = cv2.perspectiveTransform(seg.reshape(-1, 1, 2), Hh).reshape(-1, 2)
                    cv2.line(im, tuple(np.round(q[0]).astype(int)), tuple(np.round(q[1]).astype(int)), (0, 255, 0), 2 if t in (0, 8) else 1)
            for i, j, kind in bc.get("flag", []):
                q = cv2.perspectiveTransform(np.array([[[i, j], [i + 1, j], [i + 1, j + 1], [i, j + 1]]], np.float64), Hh)[0]
                cv2.polylines(im, [np.round(q).astype(np.int32)], True, (0, 0, 255) if kind == "outside" else (0, 140, 255), 3)
            txt = f"{k}  outside {bc['outside']}  bad {bc['bad']}"
            cv2.putText(im, txt, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(im, txt, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            tiles.append(im)
        for p in range(0, len(tiles), 12):
            part = tiles[p:p + 12]
            while len(part) % 3:
                part.append(np.zeros_like(tiles[0]))
            cv2.imwrite(f"{out}/{name}_{p // 12:02d}.jpg", np.vstack([np.hstack(part[i:i + 3]) for i in range(0, len(part), 3)]), [cv2.IMWRITE_JPEG_QUALITY, 80])


if __name__ == "__main__":
    main()
