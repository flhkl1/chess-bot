"""Where the board REALLY is, seen by the wrist camera (2026-12-03, long arm): hover over squares, look straight at the lattice.

For each square: the arm hovers (plan_hover, empty board), holds still, one wrist frame is grabbed (undistorted by the rig). The board model's
lattice corners near the square are projected into it through the camera pose (twin FK at the MEASURED joints, mapped back to the real
frame, times the solved mount calib/wrist_hand_eye.json: the same chain as wrist_look.WristLocator.cam_pose). Each projected corner is
refined to the real X-corner with cv2.cornerSubPix (accepted only if it is a saddle: two dark and two light quadrants), and both are
intersected with the board plane: the difference is the model's error there, in mm, in the robot frame.

The match assumes the model is less than half a square off (the corner search window): the overlay image of every look (model grid red,
found corners green) is saved for a human (or the agent) to check that before the numbers are used. `fit_rigid` turns all offsets into one
x / y / yaw correction of the board model."""
from __future__ import annotations

import time
from pathlib import Path

import cv2
import numpy as np

from . import handeye as H
from . import refine as R
from .cameras import Undistort


def lattice_points(bm) -> dict:
    """{(f, r): xyz m} for the 9 x 9 lattice corners of the playing area, from the board model's corners (bilinear on the 4 corners)."""
    c = {k: np.asarray(v, float) / 1000.0 for k, v in bm.corners_mm.items()}
    out = {}
    for f in range(9):
        for r in range(9):
            u, v = f / 8.0, r / 8.0
            out[(f, r)] = (1 - u) * (1 - v) * c["a1"] + u * (1 - v) * c["h1"] + u * v * c["h8"] + (1 - u) * v * c["a8"]
    return out


def board_point(bm, f, r):
    """xyz (m) of the point (f, r) in squares on the playing area (0..8 each; a1's outer corner = (0, 0)), bilinear on the model's corners."""
    c = {k: np.asarray(v, float) / 1000.0 for k, v in bm.corners_mm.items()}
    u, v = f / 8.0, r / 8.0
    return (1 - u) * (1 - v) * c["a1"] + u * (1 - v) * c["h1"] + u * v * c["h8"] + (1 - u) * v * c["a8"]


def gripper_mask(h, w):
    """True where the image shows the board and not the jaws (the closed jaws fill the bottom middle of every wrist frame)."""
    m = np.ones((h, w), bool)
    m[int(0.62 * h):, int(0.30 * w):int(0.70 * w)] = False
    return m


def is_saddle(gray, uv, half=6):
    """True if the patch around uv looks like a chessboard X-corner: diagonal quadrants alike, adjacent ones different."""
    x, y = int(round(uv[0])), int(round(uv[1]))
    h, w = gray.shape
    if not (half + 1 <= x < w - half - 1 and half + 1 <= y < h - half - 1):
        return False
    q = [float(gray[y - half:y - 1, x - half:x - 1].mean()), float(gray[y - half:y - 1, x + 2:x + half + 1].mean()),
         float(gray[y + 2:y + half + 1, x + 2:x + half + 1].mean()), float(gray[y + 2:y + half + 1, x - half:x - 1].mean())]   # TL TR BR BL
    a, b = (q[0] + q[2]) / 2, (q[1] + q[3]) / 2
    return abs(a - b) > 40 and abs(q[0] - q[2]) < 0.5 * abs(a - b) and abs(q[1] - q[3]) < 0.5 * abs(a - b)


class WristBoard:
    def __init__(self, twin, cfg, bm):
        self.tw, self.cfg, self.bm = twin, cfg, bm
        self.mount = H.load_mount(cfg.hand_eye)
        self.und = Undistort(Path(cfg.intrinsics_dir) / "camera_intrinsics_wrist.json")
        self.K = self.und.newK
        self.lat = lattice_points(bm)
        n = np.asarray(bm.normal, float)
        self.n = n / np.linalg.norm(n)
        self.p0 = np.asarray(bm.center_mm, float) / 1000.0

    def cam_pose(self, q5):
        Tg = H.gripper_pose(self.tw.kin, q5)
        L = self.tw.L
        if L.scene_tilt:
            Rt = np.asarray(L.scene_tilt, float).reshape(3, 3)
            C = np.asarray(L.tilt_center, float)
            T = np.eye(4)
            T[:3, :3] = Rt.T @ Tg[:3, :3]
            T[:3, 3] = C + Rt.T @ (Tg[:3, 3] - C)
            Tg = T
        return Tg @ self.mount

    def to_plane(self, Tbc, uv):
        """Pixel (undistorted, newK) -> point on the board plane (robot frame, m)."""
        ray = np.linalg.inv(self.K) @ np.array([uv[0], uv[1], 1.0])
        d = Tbc[:3, :3] @ ray
        o = Tbc[:3, 3]
        t = float(self.n @ (self.p0 - o) / (self.n @ d))
        return o + t * d

    def align(self, gray, Tbc, search_mm=15.0, step_mm=1.0):
        """Coarse board offset (dx, dy) mm in the robot frame: the shift of the model whose predicted dark / light squares best match the
        image (4 x 4 samples inside every square). A one-square shift along a file or a rank flips the colours, but a DIAGONAL one does not
        (diagonal neighbours share a colour): the pattern repeats at (+-27, +-27) mm, so the search stays inside +-15 mm (2026-12-03: a
        +-30 mm search matched that alias at h8 and a1). -> (dx, dy, score, n_samples)."""
        h, w = gray.shape
        mask = gripper_mask(h, w)
        P, sgn = [], []
        for f in range(8):
            for r in range(8):
                for a_ in (0.2, 0.4, 0.6, 0.8):
                    for b_ in (0.2, 0.4, 0.6, 0.8):
                        P.append(board_point(self.bm, f + a_, r + b_))
                        sgn.append(-1.0 if (f + r) % 2 == 0 else 1.0)          # a1 (f 0, r 0) is a dark square
        P, sgn = np.array(P), np.array(sgn)
        g = gray.astype(float)
        best = (-1e9, 0.0, 0.0, 0)
        steps = np.arange(-search_mm, search_mm + 1e-9, step_mm) / 1000.0
        for dx in steps:
            for dy in steps:
                uv, z = R.project_points(Tbc, self.K, P + [dx, dy, 0.0])
                ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
                ok = (z > 0) & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
                ok[ok] &= mask[vi[ok], ui[ok]]
                if ok.sum() < 40:
                    continue
                vals = g[vi[ok], ui[ok]]
                sc = float(np.mean(sgn[ok] * (vals - np.median(vals))))
                if sc > best[0]:
                    best = (sc, dx * 1000.0, dy * 1000.0, int(ok.sum()))
        return best[1], best[2], best[0], best[3]

    def look(self, frame_bgr, q5, square_px=None):
        """-> dict(offsets_mm [(f, r, dx, dy)], vis image, n_found, n_projected)."""
        img = frame_bgr                    # the rig's CvCamera already undistorts to this same newK (cameras.open_rig)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        Tbc = self.cam_pose(q5)
        cdx, cdy, score, nsamp = self.align(gray, Tbc, search_mm=0.55 * float(self.bm.square_mm))   # coarse: the colour pattern; +-0.55 square (15 mm at 27.25 mm squares, 23 mm at 42 mm): the diagonal alias sits one square away (main 2026-12-05)
        keys = list(self.lat)
        P = np.array([self.lat[k] for k in keys]) + [cdx / 1000.0, cdy / 1000.0, 0.0]
        uv, z = R.project_points(Tbc, self.K, P)
        h, w = gray.shape
        vis = img.copy()
        found, offs, corners = 0, [], []
        for k, (u, v), zz in zip(keys, uv, z):
            if zz <= 0 or not (40 <= u < w - 40 and 40 <= v < h - 40) or not gripper_mask(h, w)[int(v), int(u)]:
                continue
            cv2.circle(vis, (int(u), int(v)), 5, (0, 0, 255), 2)
            win = int(max(6, min(40, 0.3 * (square_px or 80))))
            pt = np.array([[[u, v]]], np.float32)
            cv2.cornerSubPix(gray, pt, (win, win), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01))
            fu, fv = pt[0, 0]
            if not is_saddle(gray, (fu, fv)) or np.hypot(fu - u, fv - v) > 0.9 * win:
                continue
            found += 1
            cv2.circle(vis, (int(round(fu)), int(round(fv))), 4, (0, 255, 0), -1)
            cv2.line(vis, (int(u), int(v)), (int(round(fu)), int(round(fv))), (0, 255, 255), 1)
            pm = np.asarray(self.lat[k], float)                 # the MODEL's lattice point (unshifted)
            pf = self.to_plane(Tbc, (fu, fv))
            offs.append((k[0], k[1], 1000.0 * (pf[0] - pm[0]), 1000.0 * (pf[1] - pm[1]), pm))
            corners.append([int(k[0]), int(k[1]), round(float(fu), 2), round(float(fv), 2)])
        mask = gripper_mask(h, w)
        vis[~mask] = (vis[~mask] * 0.5).astype(vis.dtype)
        return dict(offsets=offs, vis=vis, n_found=found, coarse_mm=(round(cdx, 1), round(cdy, 1)), score=round(score, 1), samples=nsamp, corners=corners)


def fit_rigid(offs):
    """Model lattice points pm (m) and their measured offsets -> the 2D rigid correction (dx, dy mm, yaw deg about the points' centroid)."""
    P = np.array([o[4][:2] for o in offs]) * 1000.0
    Q = P + np.array([[o[2], o[3]] for o in offs])
    cp, cq = P.mean(0), Q.mean(0)
    H_ = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H_)
    Rm = Vt.T @ U.T
    if np.linalg.det(Rm) < 0:
        Vt[-1] *= -1
        Rm = Vt.T @ U.T
    yaw = float(np.degrees(np.arctan2(Rm[1, 0], Rm[0, 0])))
    res = Q - ((P - cp) @ Rm.T + cq)
    return dict(dx_mm=float(cq[0] - cp[0]), dy_mm=float(cq[1] - cp[1]), yaw_deg=yaw, centroid_mm=cp.tolist(),
                rms_mm=float(np.sqrt((res ** 2).sum(1).mean())), n=len(offs), R=Rm)


def apply_rigid(bm_dict, fit):
    """The board model dict moved by the fitted 2D rigid correction (corners, centre, origin, files/ranks directions, yaw)."""
    Rm, cp = np.asarray(fit["R"]), np.asarray(fit["centroid_mm"])
    d = np.array([fit["dx_mm"], fit["dy_mm"]])
    out = dict(bm_dict)

    def mv(p):
        p = np.asarray(p, float).copy()
        p[:2] = (p[:2] - cp) @ Rm.T + cp + d
        return p.tolist()

    out["corners_mm"] = {k: mv(v) for k, v in bm_dict["corners_mm"].items()}
    for key in ("center_mm", "origin_mm"):
        if key in bm_dict:
            out[key] = mv(bm_dict[key])
    for key in ("files_dir", "ranks_dir"):
        if key in bm_dict:
            v = np.asarray(bm_dict[key], float).copy()
            v[:2] = Rm @ v[:2]
            out[key] = v.tolist()
    out["yaw_deg"] = float(bm_dict.get("yaw_deg", 0.0)) + fit["yaw_deg"]
    return out


def run(sess, squares, height=None, out_dir=None, settle_s=0.8, heights=None):
    """Hover over each square on an EMPTY board, look, collect the lattice offsets. -> (offsets, per-square report).
    heights: several hover heights (m), each square at each; every look's raw frame (PNG), measured joints and found corners (lattice index +
    sub-pixel position) go to out_dir/wrist_board_looks.json for the kinematic fit (scripts/long_arm/fit_kinematics.py)."""
    import chess
    cam = sess.rig.get("wrist")
    if cam is None:
        raise RuntimeError("no wrist camera in the rig (cam_wrist)")
    wb = WristBoard(sess.twin, sess.cfg, sess.bm)
    empty = chess.Board(None)
    sess.go_ready(empty)
    allo, rep = [], {}
    sq_px = None
    h_ = height or sess.cfg.hover_height_m
    king_clear = sess.twin.L.piece_height("king") + 0.006 + 0.004
    floor = sess.twin.L.top_max + min(h_, king_clear + 0.015) - 0.015          # as Session.hover_squares
    looks = {}
    sweep = []
    jobs = [(sq, hh) for hh in (heights or [h_]) for sq in squares]
    for sq, h_ in jobs:
        floor = sess.twin.L.top_max + min(h_, king_clear + 0.015) - 0.015
        sess.out(f"wrist board check: hovering over {sq} at {h_ * 1000:.0f} mm")
        q0 = sess.q_now()
        sess.execute(sess.twin.plan_hover(empty, [sq], q0, h_, True), floor=floor, lock=q0[5])     # square to square: no trip back to park in between
        time.sleep(settle_s)
        q = np.median(np.array([sess.q_now() for _ in range(3)]), 0)
        looks[sq] = [float(v) for v in q[:5]]
        for _ in range(3):                         # flush stale frames
            cam.latest()
            time.sleep(0.05)
        frame = cam.latest()
        info = wb.look(frame, q[:5], sq_px)
        if out_dir is not None:
            import json
            tag = f"{sq}_{int(round(h_ * 1000))}"
            cv2.imwrite(str(Path(out_dir) / f"wrist_board_{tag}.jpg"), info["vis"])
            cv2.imwrite(str(Path(out_dir) / f"wrist_board_{tag}_raw.png"), cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            (Path(out_dir) / "wrist_board_q.json").write_text(json.dumps(looks))
            sweep.append(dict(square=sq, height_m=h_, q=[float(v) for v in q[:5]], image=f"wrist_board_{tag}_raw.png", corners=info.get("corners", [])))
            (Path(out_dir) / "wrist_board_looks.json").write_text(json.dumps(sweep))
        o = info["offsets"]
        if o:
            dx, dy = np.median([x[2] for x in o]), np.median([x[3] for x in o])
            rep[sq] = dict(n=len(o), dx_mm=round(float(dx), 1), dy_mm=round(float(dy), 1), coarse_mm=info["coarse_mm"], score=info["score"])
            sess.out(f"  {sq}: {len(o)} lattice corners found, the board is {dx:+.1f} / {dy:+.1f} mm (x / y) from the model here")
        else:
            rep[sq] = dict(n=0)
            sess.out(f"  {sq}: no lattice corner confirmed (see the overlay image)")
        allo += o
    return allo, rep
