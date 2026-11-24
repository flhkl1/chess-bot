"""Recentre a grasp with the wrist camera: from a hover above the piece, find it in the wrist frame and measure where
it stands, so the jaw closes around the piece itself and not around the fixed cameras' estimate of it.

How (one wrist frame, the arm still):
  * the camera pose: the twin's FK at the measured joint angles (the hand-eye-corrected joint offsets are in them),
    mapped from the twin's scene frame back to the real robot frame (the merged twin rotates its scene by the
    board's tilt), times the solved mount (calib/wrist_hand_eye.json, T_gripper<-camera);
  * YOLO (the same release weights as the fixed cameras) on a crop around where the piece should be, turned so the
    piece stands upright in the crop; the box nearest the prediction is the piece;
  * the box of the MEASURED piece solid (calib/piece_profiles.json) standing on the board plane at (x, y) is
    predicted through the wrist camera, and (x, y) is fitted until it matches YOLO's box (as yolo_pieces.py does
    with two fixed cameras; here one close view).
Accepted only if the box fit is tight and the answer is near the fixed cameras' estimate; otherwise the caller keeps
the fixed cameras' estimate.
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

from . import handeye as H
from . import refine as R
from .cameras import Undistort
from .yolo_pieces import ROTS, WEIGHTS, rotate_pts, unrotate_pts

MAX_FIT_MM = 3.5          # box fit rms (mm at the piece) above which the look is not trusted
MAX_SHIFT_MM = 12.0       # a wrist answer this far from the fixed cameras' estimate is not trusted


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / max((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter, 1e-9)


class WristLocator:
    def __init__(self, twin, cfg, conf=0.15):
        from ultralytics import YOLO      # noqa: F401  (.yolo_pkgs is on sys.path via yolo_pieces)
        self.tw, self.cfg = twin, cfg
        self.mount = H.load_mount(cfg.hand_eye)
        self.und = Undistort(Path(cfg.intrinsics_dir) / "camera_intrinsics_wrist.json")
        self.K = self.und.newK
        self.det = YOLO(str(WEIGHTS))
        self.conf = conf
        prof = json.loads((Path(cfg.board_model).parent / "piece_profiles.json").read_text())["measured"]
        ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        self.shape, self.height = {}, {}
        for t, p in prof.items():                      # rings per 5 mm slice of the measured solid (piece frame, m)
            pts = []
            for k, r in enumerate(p["r"]):
                for z in (5.0 * k, min(5.0 * k + 5.0, p["h"] * 1000.0)):
                    pts += [(r * np.cos(a) / 1000, r * np.sin(a) / 1000, z / 1000) for a in ang]
            pts.append((0.0, 0.0, p["h"]))
            self.shape[t], self.height[t] = np.array(pts), p["h"]
        bm = twin.bm
        self.n = np.asarray(bm.normal, float) / np.linalg.norm(bm.normal)
        self.p0 = np.asarray(bm.center_mm, float) / 1000.0

    # -- geometry (real robot frame, metres) ---------------------------------------------------------------
    def board_z(self, x, y):
        n, p0 = self.n, self.p0
        return p0[2] - (n[0] * (x - p0[0]) + n[1] * (y - p0[1])) / n[2]

    def cam_pose(self, q5):
        Tg = H.gripper_pose(self.tw.kin, q5)                       # twin scene frame
        L = self.tw.L
        if L.scene_tilt:                                            # back to the real frame (as Twin.from_scene)
            Rt = np.asarray(L.scene_tilt, float).reshape(3, 3)
            C = np.asarray(L.tilt_center, float)
            T = np.eye(4)
            T[:3, :3] = Rt.T @ Tg[:3, :3]
            T[:3, 3] = C + Rt.T @ (Tg[:3, 3] - C)
            Tg = T
        return Tg @ self.mount

    def pred_box(self, Tbc, xy, typ):
        P = self.shape[typ] + [xy[0], xy[1], self.board_z(xy[0], xy[1])]
        uv, z = R.project_points(Tbc, self.K, P)
        if (z <= 0).any():
            return None
        return np.array([*uv.min(0), *uv.max(0)])

    # -- the look ---------------------------------------------------------------------------------------------
    def locate(self, rgb, q5, typ, xy_guess):
        """rgb: an UNDISTORTED wrist frame (cameras.CvCamera.latest()); q5: the joints when it was taken.
        -> (xy or None, info dict with the reasons and a BGR overlay under 'vis')."""
        Tbc = self.cam_pose(q5)
        guess = np.asarray(xy_guess, float)
        pb = self.pred_box(Tbc, guess, typ)
        img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        h, w = img.shape[:2]
        info = {"typ": typ, "guess_mm": (guess * 1000).round(1).tolist()}
        if pb is None or pb[2] < 0 or pb[3] < 0 or pb[0] >= w or pb[1] >= h:
            return None, {**info, "why": "the piece is not in the wrist camera's view from this pose"}
        # YOLO on the whole frame in all four orientations: the wrist view (steep, close, the taped fingers in it) is far
        # from its training views, so the class names are unreliable and a tight crop finds nothing (2026-11-21, the
        # 16:20 pawn: nothing at 1.5x crops; P / n / b / a rotated B on full frames). The class does not matter (the
        # piece type is known): any box that overlaps the predicted outline of THIS piece (IoU >= 0.3) is a candidate.
        boxes = []
        for rot in ROTS:
            im = cv2.rotate(img, rot) if rot is not None else img
            r = self.det.predict(im, imgsz=640, conf=self.conf, verbose=False)[0]
            for b, c, p in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
                q = unrotate_pts(np.array([[b[0], b[1]], [b[2], b[3]]]), rot, w, h)
                bb = np.array([*q.min(0), *q.max(0)])
                boxes.append((bb, r.names[int(c)], float(p), _iou(bb, pb)))
        info["yolo"] = [(n, round(p, 2), round(o, 2)) for _, n, p, o in boxes if o > 0.05]
        vis = img.copy()
        cv2.rectangle(vis, tuple(pb[:2].astype(int)), tuple(pb[2:].astype(int)), (0, 0, 255), 2)       # predicted (guess)
        info["vis"] = vis
        cands = [b for b in boxes if b[3] >= 0.3]
        if not cands:
            return None, {**info, "why": "no YOLO box overlaps the expected outline of the piece"}
        box, cls, cf, _ = max(cands, key=lambda b: b[3] + 0.2 * b[2])
        cv2.rectangle(vis, tuple(box[:2].astype(int)), tuple(box[2:].astype(int)), (255, 128, 0), 2)  # YOLO
        cam_c = Tbc[:3, 3]

        def cost(xy):
            pbx = self.pred_box(Tbc, xy, typ)
            if pbx is None:
                return 1e9
            mm_per_px = np.linalg.norm(np.array([xy[0], xy[1], self.board_z(*xy)]) - cam_c) / self.K[0, 0]
            return float(np.mean(np.square((pbx - box) * mm_per_px * 1000)))
        xy, best = guess.copy(), cost(guess)
        for step in (0.004, 0.002, 0.001, 0.0005, 0.00025):
            improved = True
            while improved:
                improved = False
                for d in ((step, 0), (-step, 0), (0, step), (0, -step)):
                    c = cost(xy + d)
                    if c < best:
                        xy, best, improved = xy + d, c, True
        rms = float(np.sqrt(best))
        shift = float(np.linalg.norm(xy - guess) * 1000)
        fb = self.pred_box(Tbc, xy, typ)
        if fb is not None:
            cv2.rectangle(vis, tuple(fb[:2].astype(int)), tuple(fb[2:].astype(int)), (0, 255, 0), 2)  # fitted
        info.update(xy_mm=(xy * 1000).round(1).tolist(), fit_rms_mm=round(rms, 2), shift_mm=round(shift, 1), yolo_box=cls, yolo_conf=round(cf, 2))
        for i, s in enumerate((f"guess (red) -> wrist fit (green): shift {shift:.1f} mm, box fit {rms:.1f} mm", f"YOLO {cls} {cf:.2f} (blue)")):
            cv2.putText(vis, s, (20, 40 + 35 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5)
            cv2.putText(vis, s, (20, 40 + 35 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        if rms > MAX_FIT_MM:
            return None, {**info, "why": f"box fit {rms:.1f} mm > {MAX_FIT_MM} mm (YOLO's box is not this piece's outline)"}
        if shift > MAX_SHIFT_MM:
            return None, {**info, "why": f"{shift:.1f} mm from the fixed cameras' estimate (> {MAX_SHIFT_MM} mm): not trusted"}
        return xy, info
