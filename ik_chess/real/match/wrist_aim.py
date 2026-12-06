"""Where the piece to pick really stands, measured by the wrist camera from the hover over it, just before the descent.

Why (2026-12-05, runs 142801 / 150209 / 150714): the long arm lands 3-9 mm off open loop and the board grasp tolerates ~2 mm, so 14 of 14
tour picks missed; the wrist frames at the hover showed the pawn beside the moving jaw, which then landed on it. The camera rides on the
gripper: the piece's position measured through the arm's own (wrong by a few mm) forward kinematics comes out wrong by the same few mm,
so aiming the grasp at the MEASURED position puts the jaws where the piece is (the error cancels; what is left is the change of the
error between the hover and the grasp, ~7 cm lower).

The locator is PiecePose (YOLO11s-pose, release piecepose-v1: type, colour, base and top points of every piece; Yuan's closed loop,
src/closed_loop/perceive.py). The wrist camera looks forward and down from behind the jaws, so standing pieces point their heads down in
its frame; turned 180 degrees the frame looks like PiecePose's training views. The base point's ray meets the board top: the piece's
centre in the twin's (scene) frame, the frame of `where` and Layout.square_xy.
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

from ..paths import ROOT

WEIGHTS = ROOT / "weights" / "piecepose-v1" / "pose_v1_mix.pt"
MAX_MM = 12.0           # a detection farther than this from where the piece should stand is another piece (squares 27.25 mm)...
MAX_TYPED_MM = 30.0     # ...unless it is the one piece of the expected type and colour this near (runs 150714 / 160626: a pawn 16 and
                        # 21.5 mm from the plan; aimed at the plan, the moving jaw came down on it and knocked it over)
TRUST_TYPE = 0.45       # a look moves the aim only for the expected type at this confidence, or the expected colour at TRUST_COLOUR:
TRUST_COLOUR = 0.6      # tour 162541 missed d5 / c5 on a pawn read as 'b' 0.29 and 'k' 0.45 with the base 5-10 mm off the real one
STAND_MISS = 0.3        # squares: a standing piece's top ray passes this close to the vertical through its base...
STAND_LOW = 0.3         # ...at least this high over the board (src/pieces/yolo/canon/scene.py's test); else it lies on its side
CONF = 0.25


def rocm_safe_nms():
    """On ROCm, ultralytics' own torch NMS instead of torchvision's (with the Ryzen iGPU visible next to the RX 6800 XT, torchvision's NMS
    segfaults inside predict; same fix as src/closed_loop/perceive.py)."""
    import torch
    if not getattr(torch.version, "hip", None):
        return
    import ultralytics.utils.nms as N
    if not hasattr(N, "TorchNMS") or getattr(N.nms_boxes, "torch_only", False):
        return

    def nms_boxes(boxes, scores, iou, rotated=False):
        if rotated:
            return N.TorchNMS.fast_nms(boxes, scores, iou, iou_func=N.batch_probiou)
        return N.TorchNMS.nms(boxes, scores, iou)
    nms_boxes.torch_only = True
    N.nms_boxes = nms_boxes


def load_bias(arm):
    """(along, across) m: the look's bias at the hover in the jaw frame (scripts/long_arm/look_calib.py), or (0, 0)."""
    import json
    p = ROOT / "calib" / f"wrist_aim_{arm}.json"
    if not p.exists():
        return 0.0, 0.0
    d = json.loads(p.read_text())
    return float(d.get("along_mm", 0.0)) / 1000.0, float(d.get("across_mm", 0.0)) / 1000.0


class WristAim:
    def __init__(self, tw, mount, K, weights=None, device="cpu", imgsz=1280, conf=CONF, bias=(0.0, 0.0)):
        if str(ROOT / ".yolo_pkgs") not in sys.path:
            sys.path.insert(0, str(ROOT / ".yolo_pkgs"))            # ultralytics (AGPL) lives outside the venv
        from ultralytics import YOLO
        if str(device) != "cpu":
            rocm_safe_nms()
        self.tw, self.mount, self.K = tw, np.asarray(mount, float), np.asarray(K, float)
        self.Ki = np.linalg.inv(self.K)
        self.model = YOLO(str(weights or WEIGHTS))
        self.device, self.imgsz, self.conf = device, imgsz, conf
        self.names = self.model.names
        self.bias = np.asarray(bias, float)          # (along, across) m in the jaw frame: subtracted from every measured position

    def jaw_dir(self, q5):
        """Unit (2,): the jaw axis of the pose, on the board (the frame of the bias)."""
        _, _, j = self.tw.kin.tilt_yaw(np.asarray(q5, float)[:5])
        j = np.asarray(j, float)[:2]
        return j / max(float(np.linalg.norm(j)), 1e-9)

    def warmup(self, size=(1280, 720)):
        """The first pass of a process costs ~0.7 s on a CPU: spend it before the game."""
        self.detect(np.zeros((int(size[1]), int(size[0]), 3), np.uint8))

    def detect(self, rgb):
        """-> base (n, 2), top (n, 2) in the frame's pixels, letters (n,), conf (n,)."""
        import cv2
        bgr = cv2.rotate(np.ascontiguousarray(rgb[..., ::-1]), cv2.ROTATE_180)
        r = self.model.predict(bgr, imgsz=self.imgsz, conf=self.conf, iou=0.6, verbose=False, device=self.device, max_det=60)[0]
        if r.keypoints is None or not len(r.boxes):
            return np.zeros((0, 2)), np.zeros((0, 2)), [], np.zeros(0)
        h, w = rgb.shape[:2]
        kp = np.array([w - 1, h - 1], float) - r.keypoints.xy.cpu().numpy()          # back from the turned frame
        return kp[:, 0], kp[:, 1], [self.names[int(c)] for c in r.boxes.cls.cpu().numpy()], r.boxes.conf.cpu().numpy()

    def cam_pose(self, q5):
        """T_scene<-camera: the twin's gripper pose (its own frame, where the pieces are planned) and the hand-eye mount."""
        from ..handeye import gripper_pose
        return gripper_pose(self.tw.kin, np.asarray(q5, float)[:5]) @ self.mount

    def on_plane(self, T, uv, z):
        """Points (n, 2) where the rays through pixels uv meet the plane at height z (scene frame); NaN behind the camera."""
        uv = np.asarray(uv, float).reshape(-1, 2)
        d = (T[:3, :3] @ (self.Ki @ np.c_[uv, np.ones(len(uv))].T)).T
        C = T[:3, 3]
        s = (z - C[2]) / np.where(np.abs(d[:, 2]) < 1e-9, 1e-9, d[:, 2])
        xy = C[None, :2] + s[:, None] * d[:, :2]
        xy[s <= 0] = np.nan
        return xy

    def locate(self, rgb, q5, xy_plan, letter=None, max_mm=MAX_MM):
        """The piece expected near xy_plan (m, scene frame), seen in the undistorted wrist frame `rgb` taken at joints q5.
        letter: its PiecePose letter (P..K white, p..k black); a detection of the right colour and type wins over a nearer other one.
        -> (xy (2,) or None, info)."""
        t0 = time.monotonic()
        base, top, names, cf = self.detect(rgb)
        T = self.cam_pose(q5)
        z = float(self.tw.L.top_at(np.asarray(xy_plan, float)))
        xy = self.on_plane(T, base, z) if len(names) else np.zeros((0, 2))
        if len(names) and np.any(self.bias):
            j = self.jaw_dir(q5)
            xy = xy - (self.bias[0] * j + self.bias[1] * np.array([-j[1], j[0]]))[None]
        d = np.linalg.norm(xy - np.asarray(xy_plan, float)[None], axis=1) * 1000.0 if len(names) else np.zeros(0)
        d = np.where(np.isfinite(d), d, 1e9)
        info = {"n": len(names), "ms": round((time.monotonic() - t0) * 1000.0, 1), "z_mm": round(z * 1000.0, 1),
                "dets": [(n, round(float(c), 2), round(float(dd), 1)) for n, c, dd in sorted(zip(names, cf, d), key=lambda t: t[2])][:6]}
        near = [i for i in range(len(names)) if d[i] <= max_mm]
        same = [i for i in range(len(names)) if letter is not None and names[i] == letter and d[i] <= MAX_TYPED_MM]
        same = same if len(same) == 1 else [i for i in same if d[i] <= max_mm]      # two of its kind this near: only a near one is it
        colour = [i for i in near if letter is not None and names[i].isupper() == letter.isupper()]
        pool = same or colour or near
        if not pool:
            info["why"] = f"no piece within {max_mm:.0f} mm of the plan ({len(names)} seen)"
            return None, info
        i = min(pool, key=lambda k: d[k])
        miss, high = self.stand(T, base[i], top[i], z)
        sq = float(self.tw.L.square)
        info.update(letter=names[i], conf=round(float(cf[i]), 2), shift_mm=[round(float(v) * 1000.0, 1) for v in xy[i] - np.asarray(xy_plan, float)],
                    d_mm=round(float(d[i]), 1), base_px=[round(float(v), 1) for v in base[i]], top_px=[round(float(v), 1) for v in top[i]],
                    matched="type" if same else ("colour" if colour else "nearest"), stand_miss_mm=round(miss * 1000.0, 1),
                    stand_h_mm=round(high * 1000.0, 1))
        if miss > STAND_MISS * sq or high < STAND_LOW * sq:
            info["why"] = f"the {names[i]} lies on its side (top {miss * 1000:.0f} mm off its base's vertical, {high * 1000:.0f} mm up)"
            info["lying"] = True
            return None, info
        if letter is not None and not ((names[i] == letter and cf[i] >= TRUST_TYPE) or
                                       (names[i].isupper() == letter.isupper() and cf[i] >= TRUST_COLOUR)):
            info["why"] = f"read {names[i]} {cf[i]:.2f} where a {letter} should stand: not trusted"
            return None, info
        return xy[i].copy(), info

    def stand(self, T, base_px, top_px, z):
        """(miss, height) m: how far the ray through the top point passes from the vertical through the base on the board, and how
        high above the board it passes closest. A standing piece: small miss, about its height up."""
        b = self.on_plane(T, base_px, z)[0]
        C = T[:3, 3]
        dr = T[:3, :3] @ (self.Ki @ np.r_[np.asarray(top_px, float), 1.0])
        dxy = dr[:2]
        n2 = max(float(dxy @ dxy), 1e-12)
        w = b - C[:2]
        miss = abs(dxy[0] * w[1] - dxy[1] * w[0]) / np.sqrt(n2)
        high = C[2] + (w @ dxy) / n2 * dr[2] - z
        return float(miss), float(high)

    def annotate(self, rgb, T, xy_plan, xy_found, info):
        """BGR picture of the look: every base point (cyan), the plan (red cross), the chosen piece (green)."""
        import cv2
        img = np.ascontiguousarray(rgb[..., ::-1]).copy()
        z = float(info.get("z_mm", 0.0)) / 1000.0

        def px(xy):
            p = T[:3, :3].T @ (np.r_[xy, z] - T[:3, 3])
            if p[2] <= 0:
                return None
            u = self.K @ (p / p[2])
            return int(round(u[0])), int(round(u[1]))
        pp = px(xy_plan)
        if pp:
            cv2.drawMarker(img, pp, (0, 0, 255), cv2.MARKER_CROSS, 30, 3)
        if xy_found is not None:
            pf = px(xy_found)
            if pf:
                cv2.circle(img, pf, 12, (0, 255, 0), 3)
        txt = f"{info.get('letter', '-')} {info.get('conf', 0):.2f} shift {info.get('shift_mm')} mm" if xy_found is not None else info.get("why", "")
        cv2.putText(img, txt, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        return img


def save_look(path: Path, img):
    import cv2
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), img)
