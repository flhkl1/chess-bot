"""What the controller measures in a wrist frame, all in the board frame B (metres: origin at the board centre on its top surface, x along
the files a..h, y along the ranks 1..8, z up). No arm kinematics enter a measurement except to pick which whole square is which.

board_pose(img, T_B_cam_pred, trusted): the corner model (src/board/corners, run on the half-size frame it was trained on). With a trusted
    prediction (the previous measured frame moved by the commanded motion) the 49 inner corners are projected and paired with the
    detections (track_pose: within 0.3 then 0.15 of the local square, trimmed PnP); this works from 40 to 150 px squares and with the
    held piece in the middle of the frame. Otherwise (the first look, from forward kinematics) the local lattice is built
    (locate.local_lattice: coordinates up to a whole-square shift and the 8 symmetries), every labelling is solved by PnP and the one
    nearest the predicted camera pose wins (refused when the runner-up is within 6 mm-equivalent). Poses that are not finite, below the
    board, or far from the prediction are refused.
piece(img, T_B_cam, xy_pred, letter): PiecePose (YOLO11s-pose, keypoints base and top) on the full frame (turned 180 degrees for the
    wrist view by default); the base keypoint's ray meets the board plane; the detection of the right class nearest to xy_pred (within
    0.5 square) wins. The controller fuses the keypoints over frames itself (piece_fit.fuse).
"""
import os
import sys
import time

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
CORN = os.path.join(HERE, "..", "board", "corners")
sys.path.insert(0, CORN)
sys.path.insert(0, os.path.join(HERE, "..", "board"))
import evalc as E  # noqa: E402
import locate as LOC  # noqa: E402
from model import CornerNet  # noqa: E402

INNER = np.array([[x, y] for x in range(-3, 4) for y in range(-3, 4)], float)   # inner corners, squares
DUP_SQ = 0.3                     # piece(): reads nearer each other than this (squares, 12.6 mm on 42 mm squares) are one piece
SYM2 = [np.array(m, float) for m in ([[1, 0], [0, 1]], [[0, -1], [1, 0]], [[-1, 0], [0, -1]], [[0, 1], [-1, 0]],
                                     [[0, 1], [1, 0]], [[-1, 0], [0, 1]], [[1, 0], [0, -1]], [[0, -1], [-1, 0]])]


def rocm_safe_nms():
    """On ROCm, ultralytics' own torch NMS instead of torchvision's. With a second GPU visible that ROCm does not support (the
    Ryzen iGPU next to the RX 6800 XT on Jack's PC), torchvision's NMS segfaults inside ultralytics' predict (2026-12-05;
    HIP_VISIBLE_DEVICES=0 avoids it too). The torch NMS gave the same detections as the CPU on rig frames (same fix as
    ik_chess/real/piecepose.py gpu_safe_nms on jack/piecepose-fast)."""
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


def half_kwargs():
    """predict() keywords for fp16: ultralytics 8.4 renamed half to quantize (half still works, with a warning)."""
    from ultralytics.cfg import DEFAULT_CFG_DICT
    return {"quantize": 16} if "quantize" in DEFAULT_CFG_DICT else {"half": True}


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def ray_plane(T_B_cam, K, uv):
    """Board-plane (z = 0) points under pixels uv (N x 2) seen from camera pose T_B_cam."""
    uv = np.asarray(uv, float).reshape(-1, 2)
    d = (T_B_cam[:3, :3] @ (np.linalg.inv(K) @ np.c_[uv, np.ones(len(uv))].T)).T
    C = T_B_cam[:3, 3]
    lam = -C[2] / np.where(np.abs(d[:, 2]) < 1e-9, -1e-9, d[:, 2])
    return C[None, :2] + lam[:, None] * d[:, :2], lam


def project(T_B_cam, K, P):
    T = inv(T_B_cam)
    Pc = np.asarray(P, float) @ T[:3, :3].T + T[:3, 3]
    uv = Pc @ K.T
    return uv[:, :2] / uv[:, 2:3], Pc[:, 2]


class Perception:
    def __init__(self, corner_ckpt, pose_weights, K_full, square_m, dev="cuda", yolo_base="yolo11s-pose.pt", parity=False, hinge_m=0.0, phase=True, colour_veto=True,
                 colour_sign=None, half=False):
        # the board's dark/light convention: +1 a1 dark (the standard), -1 a1 light, None = learn it per board (new_board()) from
        # the first unambiguous look. The sim's boards come in both (test stress ep9: a1 light), and the veto must never assume one.
        self.colour_sign, self.colour_sign_fixed = colour_sign, colour_sign is not None
        self.colour_veto = colour_veto       # first look: refuse a pose whose dark/light squares contradict the image (a whole-square slip)
        self.phase = phase                   # first look: lattice-free labelling (phase_pose) when the lattice cannot be built or is ambiguous
        self.parity = parity                 # first look: drop labellings whose dark/light squares contradict the image
        # Three limits the real rig needed wider (run_real.perception sets them; the values here are the simulation's, as tested):
        self.rms_max = None                  # px at half size; None: a labelling is dropped above 2.5 (lattice) and 2.0 (shifts)
        self.fk_gate = 0.025                 # m: a first look's pose is refused farther than this from the FK prediction
        self.any_class_sq = 0.35             # squares: a piece of ANOTHER class is taken as the square's piece within this
        self.hinge = float(hinge_m)          # folding board: extra gap between ranks 4 and 5 (the long rig's board: 2.1 mm)
        self.K = np.asarray(K_full, float)
        self.Kh = self.K.copy()
        self.Kh[:2] /= 2.0
        self.s = square_m
        self.dev = dev
        gpu = str(dev).startswith("cuda")
        self.pdev = 0 if gpu else dev    # PiecePose's device (Jack's PC: the RX 6800 XT is "cuda" under ROCm torch)
        self.cm = CornerNet(yolo_base).to(dev).eval()
        self.cm.load_state_dict(torch.load(corner_ckpt, map_location=dev))
        from ultralytics import YOLO
        if gpu:
            rocm_safe_nms()
        self.pm = YOLO(pose_weights)
        self.precision = half_kwargs() if (half and gpu) else {}       # fp16 PiecePose on a GPU (12-13 ms a wrist read, 17 ms in fp32)
        self.ms = {"corners": [], "piece": []}
        self.few = False                     # few_pose when a trusted look pairs too few corners for a pose (set by the caller)
        self.few_min = 3                     # ... from this many corners on
        self.few_fit = False                 # ... with the camera's height fitted too (few_pose)
        self.prior = 0                       # prior_pose with 3-5 corners: 1 on a trusted look (before few_pose), 2 also on a first look
                                             # from FK, after everything else failed (for a rig whose FK is within about 10 mm)

    def warmup(self, size=(1280, 720), imgsz=1280):
        """One pass of each model on a blank frame (w, h): the first pass of a process costs 0.7 s on a CPU and 1-4 s on the
        ROCm GPU, which would otherwise land on the first look of a pick. Its timings are not kept."""
        blank = np.zeros((int(size[1]), int(size[0]), 3), np.uint8)
        self.corners(blank)
        self.keypoints(blank, imgsz=imgsz)
        self.ms = {"corners": [], "piece": []}

    def corners(self, img):
        half = cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2), interpolation=cv2.INTER_AREA)
        t0 = time.time()
        with torch.no_grad():
            det = E.run(self.cm, half, self.dev)
        if str(self.dev).startswith("cuda"):
            torch.cuda.synchronize()
        lat = LOC.local_lattice(half, det[:, :2]) if len(det) >= 5 else {"ok": False, "n": 0}
        self.ms["corners"].append((time.time() - t0) * 1000)
        return half, det, lat

    def _pnp(self, obj, ip, guess=None, ransac=False):
        obj = np.asarray(obj, np.float64)
        ip = np.asarray(ip, np.float64)
        if guess is not None:
            Tg = inv(guess)
            rv0, tv0 = cv2.Rodrigues(Tg[:3, :3])[0], Tg[:3, 3].reshape(3, 1).copy()
        if ransac:
            # from a good guess: fit all pairs, drop residuals over max(3 px, 2.5 x median), refit (twice). OpenCV's
            # solvePnPRansac with a guess failed on 20-25 planar points that this fits to 0.2 px.
            inl = np.arange(len(obj))
            rv, tv = rv0, tv0
            for _ in range(3):
                if len(inl) < 6:
                    return None, None
                ok, rv, tv = cv2.solvePnP(obj[inl], ip[inl], self.Kh, None, rv.copy(), tv.copy(), useExtrinsicGuess=True,
                                          flags=cv2.SOLVEPNP_ITERATIVE)
                if not ok:
                    return None, None
                rp = cv2.projectPoints(obj, rv, tv, self.Kh, None)[0].reshape(-1, 2)
                e = np.linalg.norm(rp - ip, axis=1)
                inl = np.flatnonzero(e < max(3.0, 2.5 * float(np.median(e[inl]))))
            if len(inl) < 6:
                return None, None
        else:
            if guess is None:
                ok, rv, tv = cv2.solvePnP(obj, ip, self.Kh, None, flags=cv2.SOLVEPNP_IPPE)
            else:
                ok, rv, tv = cv2.solvePnP(obj, ip, self.Kh, None, rv0, tv0, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                return None, None
            inl = np.arange(len(obj))
        rv, tv = cv2.solvePnPRefineLM(obj[inl], ip[inl], self.Kh, None, rv, tv)
        T_cB = np.eye(4)
        T_cB[:3, :3], T_cB[:3, 3] = cv2.Rodrigues(rv)[0], tv.ravel()
        return inv(T_cB), inl

    def board_xyz(self, X):
        """Lattice corner coordinates (squares from the board centre, x along files, y along ranks) -> board-frame metres. A folding
        board's hinge gap (on the y = 0 line, between ranks 4 and 5) pushes each half outward by half the gap; corners on the hinge
        line stay at y = 0 (their image lies between the two square edges)."""
        X = np.asarray(X, float)
        return np.c_[X[:, 0] * self.s, X[:, 1] * self.s + np.sign(np.round(X[:, 1])) * self.hinge / 2, np.zeros(len(X))]

    def track_pose(self, det, T_B_cam_pred, min_pts=6):
        """Board pose by association with a good prediction (the previous frame's pose moved by the commanded motion): project the 49
        inner corners, pair each with the nearest detection within 0.3 of the local square size, PnP with RANSAC from the prediction,
        then pair again within 0.15 square and refine. No lattice growth, so it works when the squares span 40 to 150 px (close
        views) or when a held piece hides the middle of the frame."""
        P = self.board_xyz(INNER)
        T = T_B_cam_pred
        for rad in (0.3, 0.15):
            uv, z = project(T, self.Kh, P)
            uv2, _ = project(T, self.Kh, P + [self.s, 0, 0])
            side = np.linalg.norm(uv2 - uv, axis=1)
            h, w = 360, 640
            vis = (z > 0) & (uv[:, 0] > -10) & (uv[:, 0] < w + 10) & (uv[:, 1] > -10) & (uv[:, 1] < h + 10)
            pairs = []
            if len(det):
                D = np.linalg.norm(uv[:, None, :] - det[None, :, :2], axis=2)
                used = set()
                for i in np.argsort(D.min(1)):
                    j = int(np.argmin(D[i]))
                    if vis[i] and D[i, j] < rad * side[i] and j not in used:
                        used.add(j)
                        pairs.append((i, j))
            if len(pairs) < min_pts:
                return {"ok": False, "why": f"track {len(pairs)} corners"}
            ii, jj = np.array(pairs).T
            T_new, inl = self._pnp(P[ii], det[jj, :2], guess=T, ransac=(rad == 0.3))
            if T_new is None:
                return {"ok": False, "why": "track PnP failed"}
            T = T_new
        obj, ip = P[ii][inl], det[jj, :2][inl]
        rp, _ = project(T, self.Kh, obj)
        rms = float(np.sqrt(np.mean(np.sum((rp - ip) ** 2, 1))))
        # the corner model's error grows with the size of the squares in the frame (close views: 100-150 px squares at half size, and
        # looks at the grasp height failed at 2.1-2.4 px with 16-23 corners): allow 3% of the square's side, at least 2 px
        rms_max = max(2.0, 0.03 * float(np.median(side[ii][inl])))
        if rms > rms_max or len(inl) < min_pts:
            return {"ok": False, "why": f"track rms {rms:.1f} px, {len(inl)} corners"}
        return {"ok": True, "T": T, "n": int(len(inl)), "rms_px": rms, "shift_err": 0.0, "X": INNER[ii][inl], "pts": ip, "mode": "track"}

    def few_pose(self, det, T_B_cam_pred, min_few=3, spread_max=0.0015, fit=None):
        """Too few corners for a pose (close views at the grasp height show 3-5 between the jaws and the pieces): keep the height
        and the orientation of a TRUSTED prediction (the last measured pose moved by the commanded motion) and slide it parallel
        to the board until the corners it does see fall on their lattice points. Each paired corner's ray meets the board at a
        point; the mean offset of those points from their lattice points is the slide. Corners further than spread_max from the
        median offset are dropped. (No yaw: three corners 50 mm apart give it to a degree, which is 1.4 mm at the TCP.)
        min_few 2: a corner square or the board's far edge shows two corners only (test 3: a knight put on a8 and one taken
        from b8 went blind from 45 mm down); two are taken when their offsets are within spread_max of EACH OTHER.
        fit (self.few_fit): the slide keeps the prediction's HEIGHT, and with a view 35 deg off vertical a height error is a
        sideways error too. With the orientation known every lattice point lies on its corner's ray from the camera centre:
        least squares over the centre (three unknowns, two equations per corner). Kept when it stays within 2.5 mm sideways and
        4 mm in height of the slide, else the slide (offline, 2786 subsets of 2-5 corners of looks with a full pose: sideways
        0.44 / 1.33 / 6.33 mm -> 0.27 / 1.06 / 5.60, ungated max 12.4; 79 looks that had failed: 0.58 / 1.28 -> 0.22 / 0.74,
        height 0.42 / 1.02 / 3.45 -> 0.34 / 0.69 / 1.42)."""
        P = self.board_xyz(INNER)
        T = np.array(T_B_cam_pred, float)
        if not len(det):
            return {"ok": False, "why": "few 0 corners"}
        ii = jj = keep = None
        for rad in (0.3, 0.15):
            uv, z = project(T, self.Kh, P)
            uv2, _ = project(T, self.Kh, P + [self.s, 0, 0])
            side = np.linalg.norm(uv2 - uv, axis=1)
            vis = (z > 0) & (uv[:, 0] > -10) & (uv[:, 0] < 650) & (uv[:, 1] > -10) & (uv[:, 1] < 370)
            D = np.linalg.norm(uv[:, None, :] - det[None, :, :2], axis=2)
            pairs, used = [], set()
            for i in np.argsort(D.min(1)):
                j = int(np.argmin(D[i]))
                if vis[i] and D[i, j] < rad * side[i] and j not in used:
                    used.add(j)
                    pairs.append((i, j))
            if len(pairs) < min_few:
                return {"ok": False, "why": f"few {len(pairs)} corners"}
            ii, jj = np.array(pairs).T
            xy, lam = ray_plane(T, self.Kh, det[jj, :2])
            if (lam <= 0).any():
                return {"ok": False, "why": "few: a corner's ray misses the board"}
            d = P[ii, :2] - xy
            keep = np.linalg.norm(d - np.median(d, axis=0), axis=1) < (spread_max if len(pairs) > 2 else spread_max / 2)
            if keep.sum() < min_few:
                return {"ok": False, "why": f"few {int(keep.sum())} corners agree"}
            T = T.copy()
            T[:2, 3] += d[keep].mean(0)
        obj, ip = P[ii][keep], det[jj, :2][keep]
        rp, _ = project(T, self.Kh, obj)
        rms = float(np.sqrt(np.mean(np.sum((rp - ip) ** 2, 1))))
        if rms > max(2.0, 0.03 * float(np.median(side[ii][keep]))):
            return {"ok": False, "why": f"few rms {rms:.1f} px, {int(keep.sum())} corners"}
        out = {"ok": True, "T": T, "n": int(keep.sum()), "rms_px": rms, "shift_err": 0.0, "X": INNER[ii][keep], "pts": ip, "mode": "few"}
        if getattr(self, "few_fit", False) if fit is None else fit:
            rays = (T[:3, :3] @ (np.linalg.inv(self.Kh) @ np.c_[ip, np.ones(len(ip))].T)).T
            rays /= np.linalg.norm(rays, axis=1, keepdims=True)
            A, b = np.zeros((3, 3)), np.zeros(3)
            for pt, ray in zip(obj, rays):
                M = np.eye(3) - np.outer(ray, ray)
                A += M
                b += M @ pt
            if np.linalg.cond(A) < 1e4:
                c = np.linalg.solve(A, b)
                if np.linalg.norm(c[:2] - T[:2, 3]) < 0.0025 and abs(c[2] - T[2, 3]) < 0.004:
                    Tf = T.copy()
                    Tf[:3, 3] = c
                    rp, _ = project(Tf, self.Kh, obj)
                    out.update(T=Tf, rms_px=float(np.sqrt(np.mean(np.sum((rp - ip) ** 2, 1)))), fit_mm=((c - T[:3, 3]) * 1000).round(2).tolist())
        return out

    def prior_pose(self, det, T_B_cam_pred, min_few=3, sig_t=0.005, sig_r_deg=1.5, sig_px=1.0, max_shift=0.015):
        """Too few corners for a free pose, and the slide of few_pose does not fit them (real arm, 2026-12-06, the place on b7: five
        corners paired at the board's edge, 'few 1 corners agree', three looks lost and the pawn released blind). The slide keeps the
        prediction's height and orientation exactly; when those are a little off (the look before it had six corners itself) the
        corners' offsets differ by more than its 1.5 mm and it gives up. Here all six parameters move, each held to the prediction
        by how well the prediction is known (sig_t m, sig_r_deg), against the corners' reprojection (sig_px, half-size px): with
        three corners the pose stays near the prediction where they say nothing, with six it is nearly a free fit.
        Refused when the camera would move more than max_shift (under half a square: beyond that the nearest lattice point may be the
        wrong one) or the corners do not fit."""
        P = self.board_xyz(INNER)
        T0 = np.array(T_B_cam_pred, float)
        if not len(det):
            return {"ok": False, "why": "prior 0 corners"}
        sr = np.radians(sig_r_deg)

        def pose(x):
            T = T0.copy()
            T[:3, :3] = cv2.Rodrigues(np.asarray(x[3:], float).reshape(3, 1))[0] @ T0[:3, :3]
            T[:3, 3] = T0[:3, 3] + x[:3]
            return T

        def res(x, obj, ip):
            uv, _ = project(pose(x), self.Kh, obj)
            return np.r_[((uv - ip) / sig_px).ravel(), x[:3] / sig_t, x[3:] / sr]

        x, T, ii, jj, keep, side = np.zeros(6), T0, None, None, None, None
        for rad in (0.3, 0.2):
            uv, z = project(T, self.Kh, P)
            uv2, _ = project(T, self.Kh, P + [self.s, 0, 0])
            side = np.linalg.norm(uv2 - uv, axis=1)
            vis = (z > 0) & (uv[:, 0] > -10) & (uv[:, 0] < 650) & (uv[:, 1] > -10) & (uv[:, 1] < 370)
            D = np.linalg.norm(uv[:, None, :] - det[None, :, :2], axis=2)
            pairs, used = [], set()
            for i in np.argsort(D.min(1)):
                j = int(np.argmin(D[i]))
                if vis[i] and D[i, j] < rad * side[i] and j not in used:
                    used.add(j)
                    pairs.append((i, j))
            if len(pairs) < min_few:
                return {"ok": False, "why": f"prior {len(pairs)} corners"}
            ii, jj = np.array(pairs).T
            keep = np.ones(len(ii), bool)
            for _ in range(2):                      # fit, drop the corners more than 3 px (or 6% of a square) off, fit again
                obj, ip = P[ii][keep], det[jj, :2][keep]
                x = np.zeros(6)
                lam = 1e-3
                r = res(x, obj, ip)
                for _ in range(25):                 # Levenberg-Marquardt, numeric Jacobian (6 unknowns)
                    J = np.empty((len(r), 6))
                    for k in range(6):
                        d = np.zeros(6)
                        d[k] = 1e-6
                        J[:, k] = (res(x + d, obj, ip) - r) / 1e-6
                    A, g = J.T @ J, J.T @ r
                    step = np.linalg.solve(A + lam * np.diag(np.diag(A)), -g)
                    r2 = res(x + step, obj, ip)
                    if r2 @ r2 < r @ r:
                        x, r, lam = x + step, r2, lam * 0.3
                        if np.abs(step).max() < 1e-7:
                            break
                    else:
                        lam *= 10.0
                T = pose(x)
                rp, _ = project(T, self.Kh, P[ii])
                e = np.linalg.norm(rp - det[jj, :2], axis=1)
                k2 = e < np.maximum(3.0, 0.06 * side[ii])
                if k2.sum() < min_few:
                    return {"ok": False, "why": f"prior {int(k2.sum())} corners fit"}
                if (k2 == keep).all():
                    break
                keep = k2
        obj, ip = P[ii][keep], det[jj, :2][keep]
        rp, _ = project(T, self.Kh, obj)
        rms = float(np.sqrt(np.mean(np.sum((rp - ip) ** 2, 1))))
        if rms > max(2.0, 0.03 * float(np.median(side[ii][keep]))):
            return {"ok": False, "why": f"prior rms {rms:.1f} px, {int(keep.sum())} corners"}
        shift = float(np.linalg.norm(x[:3]))
        if shift > max_shift:
            return {"ok": False, "why": f"prior: {shift * 1000:.1f} mm from the prediction with {int(keep.sum())} corners"}
        return {"ok": True, "T": T, "n": int(keep.sum()), "rms_px": rms, "shift_err": 0.0, "X": INNER[ii][keep], "pts": ip, "mode": "prior",
                "prior_shift_mm": round(shift * 1000, 2), "prior_turn_deg": round(float(np.degrees(np.linalg.norm(x[3:]))), 2)}

    def sane(self, T, T_pred, trusted):
        """A pose is kept only if it is finite, the camera is above the board, and it lies near the prediction (8 mm after a measured
        frame, 25 mm from FK): PnP on a degenerate set can return NaN or a mirrored pose."""
        if T is None or not np.isfinite(T).all() or T[2, 3] <= 0.01:
            return False
        # from FK: fk_gate (25 mm in simulation; 45 on the rig: 2026-12-06 the team took the shoulder spring off, the arm hovered
        # 16 mm lower than its joints' model says and the true pose, 26 mm from the prediction, was refused three runs in a row.
        # A one-square slip (42 mm) is the colour test's to refuse, a diagonal one (59 mm) stays outside 45).
        return float(np.linalg.norm(T[:3, 3] - T_pred[:3, 3])) < (0.008 if trusted else self.fk_gate)

    def board_pose(self, img, T_B_cam_pred, min_pts=6, trusted=False):
        r = self._board_pose(img, T_B_cam_pred, min_pts, trusted)
        if r["ok"] and not self.sane(r["T"], T_B_cam_pred, trusted):
            d = np.linalg.norm(r["T"][:3, 3] - T_B_cam_pred[:3, 3]) * 1000 if np.isfinite(r["T"]).all() else float("nan")
            return {"ok": False, "why": f"implausible pose ({r.get('mode', 'lattice')}, {d:.1f} mm from the prediction)", "det": r.get("det")}
        return r

    @staticmethod
    def cell_shades(half, ij, pts):
        """Brightness of every lattice cell whose four corners were found, relative to the median cell: sampled in four small patches
        inset 25% from the cell's corners (a piece covers the middle of its square, rarely the corners), median of the four.
        -> (cells: N x 2 lattice coords of the lower corner, z: N brightness - median) or None under 4 cells."""
        pt_of = {(int(round(a)), int(round(b))): np.asarray(p, float) for (a, b), p in zip(ij, pts)}
        gray = cv2.cvtColor(half, cv2.COLOR_BGR2GRAY).astype(np.float32)
        H, W = gray.shape
        cells, vals = [], []
        for (i, j), p in pt_of.items():
            q = [pt_of.get((i + 1, j)), pt_of.get((i + 1, j + 1)), pt_of.get((i, j + 1))]
            if any(x is None for x in q):
                continue
            P4 = np.array([p, *q])
            c = P4.mean(0)
            side = 0.5 * (np.linalg.norm(P4[1] - P4[0]) + np.linalg.norm(P4[3] - P4[0]))
            r = max(1, int(0.06 * side))
            samp = []
            for k in range(4):
                x, y = (0.75 * P4[k] + 0.25 * c).round().astype(int)
                if r <= x < W - r and r <= y < H - r:
                    samp.append(float(np.median(gray[y - r:y + r + 1, x - r:x + r + 1])))
            if len(samp) >= 3:
                cells.append((i, j))
                vals.append(float(np.median(samp)))
        if len(cells) < 4:
            return None
        v = np.array(vals)
        return np.array(cells, float), v - np.median(v)

    @staticmethod
    def parity_score(cells, z, M, o):
        """+1: the labelling's dark squares (a1 dark: file + rank even) are the dark cells of the image; -1: they are the light ones."""
        quad = np.array([[0, 0], [1, 0], [0, 1], [1, 1]], float)
        X = (cells[:, None, :] + quad[None]) @ M.T + o                    # each cell's four corners in board squares
        ll = X.min(1)
        dark = ((ll[:, 0] + 4 + ll[:, 1] + 4) % 2) == 0
        sc = np.maximum(np.median(np.abs(z)), 1.0)
        return float(np.sum(np.where(dark, -1.0, 1.0) * np.clip(z / sc, -1, 1)) / len(z))

    def phase_pose(self, det, T_B_cam_pred, min_pts=6, img=None):
        """First look without a lattice. The detections are back-projected onto the board plane with the predicted pose; corners sit on
        whole squares, so the circular mean of their positions modulo one square gives the prediction's sub-square offset (searched
        over -6..6 deg of yaw, keeping the sharpest). The corners within 0.25 square of a whole square after removing it are labelled;
        the labelling and its whole-square shifts (+-1 per axis) are each solved by PnP and scored like the lattice candidates
        (distance to the predicted camera pose: mm + 3 x deg + 6 per corner pushed off the board), refused if the runner-up is within 6.
        The winner is refined by tracking. Needs no square adjacency, so it works when pieces break the lattice apart."""
        if len(det) < min_pts:
            return {"ok": False, "why": f"phase {len(det)} corners"}
        uv = np.asarray(det, float)[:, :2]
        xy, lam = ray_plane(T_B_cam_pred, self.Kh, uv)
        if (lam <= 0).any():
            return {"ok": False, "why": "phase: prediction looks away from the board"}
        q = xy / self.s
        c = np.median(q, 0)
        best = None
        for dg in np.arange(-6.0, 6.01, 1.0):
            a = np.radians(dg)
            R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
            qr = (q - c) @ R.T + c
            zx, zy = np.exp(2j * np.pi * qr[:, 0]).mean(), np.exp(2j * np.pi * qr[:, 1]).mean()
            sharp = abs(zx) * abs(zy)
            if best is None or sharp > best[0]:
                best = (sharp, qr, zx, zy)
        sharp, qr, zx, zy = best
        if sharp < 0.4:
            return {"ok": False, "why": f"phase: no lattice ({sharp:.2f})"}
        qc = qr - np.array([np.angle(zx), np.angle(zy)]) / (2 * np.pi)
        lab = np.round(qc)
        keep = np.linalg.norm(qc - lab, axis=1) < 0.25
        cands = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                X = lab + [dx, dy]
                on = (np.abs(X) <= 3).all(1)
                k = keep & on
                if k.sum() < min_pts:
                    continue
                obj = self.board_xyz(X[k])
                T, _ = self._pnp(obj, uv[k], guess=T_B_cam_pred)
                if T is None or not np.isfinite(T).all():
                    continue
                rp, _ = project(T, self.Kh, obj)
                rms = float(np.sqrt(np.mean(np.sum((rp - uv[k]) ** 2, 1))))
                if rms > (2.5 if self.rms_max is None else max(2.5, self.rms_max)):
                    continue
                dp = float(np.linalg.norm(T[:3, 3] - T_B_cam_pred[:3, 3])) * 1000
                cc = np.clip((np.trace(T[:3, :3].T @ T_B_cam_pred[:3, :3]) - 1) / 2, -1, 1)
                da = float(np.degrees(np.arccos(cc)))
                cands.append((dp + 3.0 * da + 6.0 * float((keep & ~on).sum()), dp, da, T, int(k.sum()), rms))
        if not cands:
            return {"ok": False, "why": "phase: no labelling fits"}
        cands.sort(key=lambda t: t[0])
        cands = self.colour_tiebreak(img, cands, 3)
        score, dp, da, T, n, rms = cands[0]
        gap = cands[1][0] - score if len(cands) > 1 else 99.0
        if gap < 6.0:
            return {"ok": False, "why": f"phase: ambiguous ({score:.0f} vs {cands[1][0]:.0f})"}
        tr = self.track_pose(det, T, min_pts)
        out = tr if tr["ok"] else {"ok": True, "T": T, "n": n, "rms_px": rms}
        out.update(mode="phase", pred_err_mm=dp, pred_err_deg=da, gap=gap, sharp=sharp)
        return out

    def colour_tiebreak(self, img, cands, iT):
        """Candidate labellings (sorted by score, pose at index iT) whose runner-up is within 6 of the best: with the board's colour
        convention known (configured, or learnt from an earlier unambiguous look), drop those whose pose puts dark squares on light
        ones (a one-square shift swaps them); the rest keep their order. No convention, or no clear colours: unchanged."""
        if img is None or self.colour_sign is None or not self.colour_veto or len(cands) < 2 or cands[1][0] - cands[0][0] >= 6.0:
            return cands
        near = [c for c in cands if c[0] - cands[0][0] < 6.0]
        sc = [self.square_colours(img, c[iT]) for c in near]
        good = [c for c, (v, n) in zip(near, sc) if n >= 8 and v * self.colour_sign > 0.15]
        bad = [c for c, (v, n) in zip(near, sc) if n >= 8 and v * self.colour_sign < -0.15]
        if not good or len(good) + len(bad) < len(near):
            return cands
        drop = {id(c) for c in bad}
        return [c for c in cands if id(c) not in drop]

    def square_colours(self, img, T):
        """How well a board pose's dark/light squares match the image: every square of the 64 that projects whole into the frame is
        sampled at four small patches 25% in from its corners (a piece stands in the middle), median of the four; the brightness
        relative to the median square, clipped to +-1 median deviation, signed (- for dark squares: a1 dark, file + rank even),
        averaged. ~ +0.5..+1 for the right squares, ~ -0.5..-1 for a pose one square off (dark and light swap). -> (score, n squares)."""
        half = cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2), interpolation=cv2.INTER_AREA) if img.shape[1] > 700 else img
        gray = cv2.cvtColor(half, cv2.COLOR_BGR2GRAY).astype(np.float32)
        H, W = gray.shape
        vals, dark = [], []
        for f in range(8):
            for r in range(8):
                C4 = self.board_xyz(np.array([[f - 4, r - 4], [f - 3, r - 4], [f - 3, r - 3], [f - 4, r - 3]], float))
                P = 0.75 * C4 + 0.25 * C4.mean(0)
                uv, z = project(T, self.Kh, P)
                if (z <= 0).any():
                    continue
                side = np.linalg.norm(uv[1] - uv[0])
                rr = max(1, int(0.06 * side))
                if side < 8 or (uv < rr).any() or (uv[:, 0] >= W - rr).any() or (uv[:, 1] >= H - rr).any():
                    continue
                v = [float(np.median(gray[int(y) - rr:int(y) + rr + 1, int(x) - rr:int(x) + rr + 1])) for x, y in uv]
                vals.append(float(np.median(v)))
                dark.append((f + r) % 2 == 0)
        if len(vals) < 4:
            return 0.0, len(vals)
        z = np.array(vals) - np.median(vals)
        sc = max(float(np.median(np.abs(z))), 1.0)
        return float(np.mean(np.where(dark, -1.0, 1.0) * np.clip(z / sc, -1, 1))), len(vals)

    def _board_pose(self, img, T_B_cam_pred, min_pts=6, trusted=False):
        r = self._board_pose_lattice(img, T_B_cam_pred, min_pts, trusted)
        if not r["ok"] and not trusted and self.phase and r.get("det") is not None:
            ph = self.phase_pose(r["det"], T_B_cam_pred, min_pts, img)
            if ph["ok"] and self.sane(ph["T"], T_B_cam_pred, False):
                ph["det"] = r["det"]
                r = ph
            else:
                r["why"] = f"{r['why']}; {ph.get('why', 'phase: implausible pose')}"
        if not r["ok"] and not trusted and getattr(self, "prior", 0) >= 2 and r.get("det") is not None and len(r["det"]) >= 3:
            # a first look that pairs too few corners for the lattice (a crowded board): the corners nearest FK's prediction, with FK
            # held looser than a tracked prediction. A prediction more than about 30 mm off would pair the neighbours one square on
            # and pass; the colour check below is what catches that (it needs four whole squares in view and a known a1 colour).
            pr = self.prior_pose(r["det"], T_B_cam_pred, min_few=4, sig_t=0.008, sig_r_deg=2.5, max_shift=0.012)
            if pr["ok"]:
                pr["det"] = r["det"]
                r = pr
            else:
                r["why"] = f"{r['why']}; {pr['why']}"
        if r["ok"] and not trusted and self.colour_veto and r.get("mode") != "track":
            sc, n = self.square_colours(img, r["T"])
            r["colours"], r["colour_squares"] = sc, n
            if self.colour_sign is None:
                # convention not known yet: learn it from an unambiguous look (prediction within 8 mm, the runner-up labelling far
                # behind); no veto before that
                if n >= 8 and abs(sc) >= 0.3 and r.get("pred_err_mm", 99.0) < 8.0 and r.get("gap", 0.0) >= 15.0:
                    self.colour_sign = float(np.sign(sc))
                    r["colour_learned"] = self.colour_sign
            elif sc * self.colour_sign < 0.0:     # right poses (sign applied) >= +0.04 on val, one-square slips <= -0.22
                return {"ok": False, "why": f"square colours contradict the pose ({sc:+.2f} over {n} squares): one square off?", "det": r.get("det")}
        return r

    def new_board(self):
        """A different board (sim: every episode): forget a learnt colour convention (a configured one stays)."""
        if not self.colour_sign_fixed:
            self.colour_sign = None

    def _board_pose_lattice(self, img, T_B_cam_pred, min_pts=6, trusted=False):
        """-> dict(ok, T (T_B_cam, metres), n, rms_px (half size), shift_err (squares), corners) or ok False with why.
        trusted: the prediction comes from the previous measured frame (sub-mm): associate by projection first (track_pose);
        otherwise (the first look, from FK) build the local lattice and pick its whole-square shift and symmetry."""
        half, det, lat = self.corners(img)
        tr_why = ""
        if trusted:
            tr = self.track_pose(det, T_B_cam_pred, min_pts)
            if tr["ok"]:
                tr["det"] = det
                return tr
            tr_why = f"{tr['why']}; "
            if getattr(self, "prior", 0) >= 1:
                pr = self.prior_pose(det, T_B_cam_pred, min_few=max(3, getattr(self, "few_min", 3)))
                if pr["ok"]:
                    pr["det"] = det
                    return pr
                tr_why = f"{tr_why}{pr['why']}; "
            if getattr(self, "few", False):
                fw = self.few_pose(det, T_B_cam_pred, min_few=getattr(self, "few_min", 3))
                if fw["ok"]:
                    fw["det"] = det
                    return fw
                tr_why = f"{tr_why}{fw['why']}; "
        if not lat.get("ok") or lat["n"] < min_pts:
            if not trusted:
                tr = self.track_pose(det, T_B_cam_pred, min_pts)
                if tr["ok"]:
                    tr["det"] = det
                    tr["mode"] = "track_fallback"
                    return tr
            return {"ok": False, "why": f"{tr_why}lattice {lat.get('n', 0)} of {len(det)} corners", "det": det}
        ij, pts = np.asarray(lat["ij"], float), np.asarray(lat["pts"], float)
        xy_pred, lam = ray_plane(T_B_cam_pred, self.Kh, pts)
        if (lam <= 0).any():
            return {"ok": False, "why": "prediction looks away from the board", "det": det}
        sq = xy_pred / self.s
        # Every labelling of the lattice (4 rotations x 4 mirrors of its axes, whole-square shifts around the prediction's) gives a
        # pose by PnP; keep the one nearest the predicted camera pose. A wrong rotation is 90 deg away and a wrong shift 27 mm
        # away, against FK errors of about 10 mm and 2 deg; back-projecting the corners with the predicted pose (the old test)
        # spreads them by the angle error over the far corners and failed at 0.5 square. A labelling that pushes real corners off
        # the board (|X| > 3) pays 6 mm per corner lost.
        shades = self.cell_shades(half, ij, pts) if self.parity else None
        cands = []
        for M in SYM2:
            u = ij @ M.T
            o0 = np.round(np.median(sq - u, axis=0))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    X = u + o0 + [dx, dy]
                    par = self.parity_score(shades[0], shades[1], M, o0 + [dx, dy]) if shades is not None else 0.0
                    keep = (np.abs(X) <= 3).all(1)
                    if keep.sum() < min_pts:
                        continue
                    obj = self.board_xyz(X[keep])
                    T, _ = self._pnp(obj, pts[keep])
                    if T is None or not np.isfinite(T).all() or T[2, 3] <= 0:
                        continue
                    rp, _ = project(T, self.Kh, obj)
                    rms = float(np.sqrt(np.mean(np.sum((rp - pts[keep]) ** 2, 1))))
                    # a sanity guard, not the selector: the whole-square shifts of one lattice fit equally well (real 42 mm wooden
                    # board, first real pick: the right labelling had 2.06 px and was dropped at 2.0, a one-square slip with
                    # fewer corners then won and the colour test refused the look)
                    if rms > (2.0 if self.rms_max is None else self.rms_max):
                        continue
                    dp = float(np.linalg.norm(T[:3, 3] - T_B_cam_pred[:3, 3])) * 1000
                    c = np.clip((np.trace(T[:3, :3].T @ T_B_cam_pred[:3, :3]) - 1) / 2, -1, 1)
                    da = float(np.degrees(np.arccos(c)))
                    score = dp + 3.0 * da + 6.0 * float((~keep).sum())
                    cands.append((score, dp, da, T, X[keep], pts[keep], rms, par))
        if not cands:
            return {"ok": False, "why": "no labelling of the lattice fits", "det": det}
        # square colours: a one-square shift swaps dark and light, so with clear evidence (|parity| > 0.3 over >= 4 cells) only the
        # labellings that agree with the image stay; the nearest wrong one is then two squares (54 mm) away, not one
        if shades is not None and max(abs(c[7]) for c in cands) > 0.3:
            agree = [c for c in cands if c[7] > 0]
            cands = agree or cands
        cands.sort(key=lambda c: c[0])
        cands = self.colour_tiebreak(img, cands, 3)
        score, dp, da, T, X, ip, rms, par = cands[0]
        gap = cands[1][0] - score if len(cands) > 1 else 99.0
        if gap < 6.0:
            return {"ok": False, "why": f"ambiguous labelling ({score:.0f} vs {cands[1][0]:.0f})", "det": det}
        return {"ok": True, "T": T, "n": int(len(X)), "rms_px": rms, "shift_err": dp / (self.s * 1000), "X": X, "pts": ip, "det": det,
                "pred_err_mm": dp, "pred_err_deg": da, "gap": gap, "parity": par}

    def keypoints(self, img, imgsz=1280, conf=0.25, rot180=True):
        """All PiecePose detections: keypoints (N x 2 x 2: base, top; full-frame px), class letters, confidences."""
        t0 = time.time()
        im = cv2.rotate(img, cv2.ROTATE_180) if rot180 else img
        r = self.pm.predict(im, imgsz=imgsz, conf=conf, iou=0.6, verbose=False, device=self.pdev, max_det=150, **self.precision)[0]
        self.ms["piece"].append((time.time() - t0) * 1000)
        if r.keypoints is None or not len(r.boxes):
            return np.zeros((0, 2, 2)), [], np.zeros(0)
        kp = r.keypoints.xy.cpu().numpy()
        if rot180:
            kp = np.array([img.shape[1] - 1, img.shape[0] - 1], float) - kp
        return kp, [self.pm.names[c] for c in r.boxes.cls.cpu().numpy().astype(int)], r.boxes.conf.cpu().numpy()

    def detect(self, img, T_B_cam, imgsz=1280, conf=0.25, rot180=True):
        """Every PiecePose detection of the frame, on the board: dict(xy N x 2: the base keypoint's ray on the board plane (B, m),
        ok N: in front of the camera, cls: the letters, conf N, kp N x 2 x 2: base and top (full-frame px))."""
        kp, names, cf = self.keypoints(img, imgsz=imgsz, conf=conf, rot180=rot180)
        if not len(names):
            return {"xy": np.zeros((0, 2)), "ok": np.zeros(0, bool), "cls": [], "conf": cf, "kp": kp}
        xy, lam = ray_plane(T_B_cam, self.K, kp[:, 0])
        return {"xy": xy, "ok": lam > 0, "cls": names, "conf": cf, "kp": kp}

    def piece(self, img, T_B_cam, xy_pred, letter, imgsz=1280, conf=0.25, rot180=True, near_sq=0.5, find_sq=0.0, others_xy=None):
        """rot180: run the model on the frame turned upside down. The wrist camera sits behind and above the jaws looking forward and
        down, so the vertical vanishing point is near the top of its image and standing pieces point their heads DOWN; PiecePose
        learned pieces from overhead views, heads up. Turned 180 degrees the wrist frame looks like its training views.
        find_sq / others_xy: the wide search for a piece that moved (see the end)."""
        t0 = time.time()
        self.last_det = None                 # every detection of this frame on the board (see detect), for the neighbours
        im = cv2.rotate(img, cv2.ROTATE_180) if rot180 else img
        r = self.pm.predict(im, imgsz=imgsz, conf=conf, iou=0.6, verbose=False, device=self.pdev, max_det=150, **self.precision)[0]
        self.ms["piece"].append((time.time() - t0) * 1000)
        if r.keypoints is None or not len(r.boxes):
            return {"ok": False, "why": "no pieces"}
        kp = r.keypoints.xy.cpu().numpy()
        if rot180:
            kp = np.array([img.shape[1] - 1, img.shape[0] - 1], float) - kp
        cls = r.boxes.cls.cpu().numpy().astype(int)
        cf = r.boxes.conf.cpu().numpy()
        xy, lam = ray_plane(T_B_cam, self.K, kp[:, 0])
        names = self.pm.names
        self.last_det = {"xy": xy, "ok": lam > 0, "cls": [names[c] for c in cls], "conf": cf, "kp": kp}
        d = np.linalg.norm(xy - np.asarray(xy_pred)[None], axis=1) / self.s
        d[lam <= 0] = 9
        same = np.array([names[c] == letter for c in cls])
        # another class: within any_class_sq (0.35 in simulation; 0.5 on the rig: on the real wooden set the classes are unreliable (a
        # pawn read as k, b, r) and a pawn the user set 17 mm off the centre of its square on purpose was refused, 2026-12-06)
        # near_sq (2026-12-16, user: "detect scenarios like this and correct it"): how far from the prediction the piece may stand, in
        # squares. 0.5 everywhere but the look after a release, which reads 0.75: a queen set down between e2 and f2 stood 0.5-0.6
        # square from e2's center, the look found nothing, and the game waited 20 min to see Qe2. Only the piece's own letter is looked
        # for farther out: another class stays within any_class_sq, since with the piece unseen, a neighbor a square away that stands a
        # little toward it would be taken for it (and re-picked onto the square by the adjust step).
        for pool, lim in ((same, near_sq), (np.ones_like(same), self.any_class_sq)):
            if (pool & (d < lim)).any():
                i = int(np.argmin(np.where(pool, d, 9)))
                return {"ok": True, "xy": xy[i], "cls": names[cls[i]], "conf": float(cf[i]), "base_px": kp[i, 0], "top_px": kp[i, 1],
                        "d_pred_sq": float(d[i]), "n": int(len(cls))}
        # find_sq (2026-12-16, user at the rig, game1216l: "if the piece has been moved, it's not checking that position ... it
        # needs to find the rook and its position with that Yolo model"): missed grasps pushed the d2 rook 20-30 mm, the hover saw it
        # in its frame beyond half a square, read "no piece", and the arm went down blind on the old spot and pushed it further. The
        # piece's own letter is looked for out to find_sq squares, nearest the prediction first, among the reads no other piece
        # explains: each other piece (others_xy, board frame: the centers of their squares) claims the read nearest its square
        # within half a square, whatever its letter, so a neighbor read with the wrong letter (the wooden set's classes are
        # unreliable) is never taken for it. (A rule "nearer the prediction than any other square" refused the rook itself: pushed
        # onto c2, it stood nearer c1's bishop square than d2, game1216l loop_059-120, while the bishop read on c1.)
        if find_sq > near_sq:
            oth = np.asarray(others_xy if others_xy is not None else np.zeros((0, 2)), float).reshape(-1, 2)
            claimed = np.zeros(len(xy), bool)
            for o in oth:
                do = np.linalg.norm(xy - o[None], axis=1) / self.s
                do[lam <= 0] = 9
                j = int(np.argmin(do))
                if do[j] < 0.5:
                    claimed[j] = True
                    # 2026-12-17 (game1216q, the g1 knight jumped 45 and 52 mm): the model can box one piece twice with two letters
                    # (the h1 rook as R and N, the f1 bishop as B and N), and the box this neighbor did not claim was taken for the
                    # unseen knight. Every read at the same spot as the claimed one is this neighbor too: two pieces' bases stand
                    # 0.6 square or more apart, so a read within DUP_SQ of the claimed one is the same piece.
                    claimed |= (np.linalg.norm(xy - xy[j][None], axis=1) / self.s < DUP_SQ) & (lam > 0)
            ok = same & (d < find_sq) & ~claimed
            if ok.any():
                i = int(np.argmin(np.where(ok, d, 9)))
                return {"ok": True, "xy": xy[i], "cls": names[cls[i]], "conf": float(cf[i]), "base_px": kp[i, 0], "top_px": kp[i, 1],
                        "d_pred_sq": float(d[i]), "n": int(len(cls)), "far": True}
        return {"ok": False, "why": f"no {letter} within {max(near_sq, find_sq):g} square of the prediction ({len(cls)} pieces)"}
