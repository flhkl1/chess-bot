"""PiecePose (src/pieces/yolo/canon, PR #471) behind the runner's two reader interfaces. Off by default.

  recogniser   calib/ik_real.json  "recogniser": {"kind": "piecepose"}      -> PiecePoseRecogniser: (64, 13) probabilities for
               the rules layer and the wrist looks (session.read_human_move), like the ViT-S recogniser.
  board reader calib/ik_real.json  "board_reader": "piecepose"               -> PiecePoseReader: the BoardReader of play.py,
               with the piece TYPE, the colour from the model, where the piece stands, and whether it lies on its side.
  optional keys of "recogniser": weights (default $IK_PIECEPOSE_WEIGHTS or weights/piecepose-v1/pose_v1_mix.pt), device, imgsz,
  frames (fresh grabs per board-reader read, majority vote; default 3).

What it does on one frame: the board crop the model was trained on (corners + focal length -> canonical crop, the frame
turned so the board's up points up, as the nov21 rig check did), one YOLO11s-pose pass, then per piece: class, box, base
and top points. The base point puts a piece on its square.

Geometry with the calibrated overhead camera (PiecePoseReader): the base ray meets the board's top surface (the plane of
calib/board_model.json) -> where the piece stands. Standing or lying is a physical test with the MEASURED piece sizes (calib/piece_profiles.json):
standing, the top point must sit one piece-height straight above the base; lying, one piece-length beside it, near the
board. The hypothesis that predicts the top point better wins; if neither comes within TOL of it, the read is `unsure`
(not a piece of this set as seen, or a bad top point: a wrist look's job). Off the board, unsure reads and weak ones are
dropped: that is where tape, cable clips and leads were read as pieces on the 12-03 frames.

Not calibrated: a square's probability of holding a piece is a hand-set curve of YOLO's confidence (OCC_MID), and YOLO
reports only its top class, so FLOOR is spread over the other classes. Weights are not in git.
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import numpy as np

from .paths import ROOT

WEIGHTS = ROOT / "weights" / "piecepose-v1" / "pose_v1_mix.pt"
LETTERS = "PNBRQKpnbrqk"
TYPES = ("pawn", "knight", "bishop", "rook", "queen", "king")
NAMES = [f + r for r in "12345678" for f in "abcdefgh"]
# Confidence -> probability. SET BY HAND (2026-12-04), not fitted: the one real validation split (ChessReD val) is too
# easy to calibrate on (6,064 of 6,135 detected squares above 0.85, all right: the fit says 0.48 -> 0.996), and the team
# found calibration does not carry over to a new set (#21). On the nov21 rig frames (development data) real pieces score
# 0.55-0.81 and the one false piece 0.48; this curve puts 0.48 at 0.83 (below cfg.uncertain_thr 0.85: a wrist look) and
# 0.55 at 0.92. FLOOR: the model reads about 95% of the types right on the rig.
OCC_MID, OCC_SLOPE = 0.35, 12.0
FLOOR = 0.05      # probability of a detected square left to the other 11 piece classes
EMPTY = 0.01      # probability of a piece on a square with no detection
OFF_CONF = 0.5    # an off-board read needs at least this confidence (clutter)
TOL = (4.0, 0.3)  # mm: a pose hypothesis fits if it predicts the top point within max(4 mm, 0.3 x the piece height)


def _paths():
    for q in (ROOT / ".yolo_pkgs", ROOT / "src" / "pieces" / "yolo" / "canon"):   # .yolo_pkgs: ultralytics (AGPL) outside the venv
        if str(q) not in sys.path:
            sys.path.insert(0, str(q))


def rot_pts(p, k, w, h):
    """Points after np.rot90(img, k) (counter-clockwise quarter turns) of a w x h image."""
    p = np.asarray(p, float).reshape(-1, 2)
    for _ in range(k % 4):
        p = np.stack([p[:, 1], w - 1 - p[:, 0]], 1)
        w, h = h, w
    return p


def upright_turns(Y, corners, w, h, f):
    """Quarter turns (np.rot90) that make the board's up direction point up in the image."""
    cam = Y.camera(np.asarray(corners, float), w, h, f)
    p, _ = Y.project(cam, np.array([[4.0, 4.0, 0.0], [4.0, 4.0, 1.0]]))
    d = p[1] - p[0]
    return (0 if d[1] < 0 else 2) if abs(d[1]) >= abs(d[0]) else (1 if d[0] > 0 else 3)


class PiecePose:
    """The model: frame + board corners (a1, h1, h8, a8 outer, pixels) + focal length -> detections in frame pixels."""

    def __init__(self, weights=None, device="cpu", imgsz=800, conf=0.05, margin=None):
        _paths()
        import canon as C
        from ultralytics import YOLO
        w = Path(weights or os.environ.get("IK_PIECEPOSE_WEIGHTS") or WEIGHTS)
        if not w.exists():
            raise FileNotFoundError(f"PiecePose weights {w} not found (set IK_PIECEPOSE_WEIGHTS or recogniser.weights)")
        self.C, self.Y = C, C.Y
        self.model, self.device, self.imgsz, self.conf = YOLO(str(w)), device, imgsz, conf
        self.margin = C.MARGIN if margin is None else margin
        self.last_seconds = 0.0

    def detect(self, bgr, corners, f):
        """-> kp (n, 2, 2) base and top points, cls (n,) 0..11 (PNBRQK light side, then dark), conf (n,), all in frame pixels."""
        t0 = time.time()
        C, Y = self.C, self.Y
        H, W = bgr.shape[:2]
        k = upright_turns(Y, corners, W, H, f)
        img = np.ascontiguousarray(np.rot90(bgr, k))
        h2, w2 = img.shape[:2]
        x0, y0, x1, y1 = C.canon_box(Y.camera(rot_pts(corners, k, W, H), w2, h2, f), w2, h2, self.margin)
        r = self.model.predict(img[y0:y1, x0:x1], imgsz=self.imgsz, conf=self.conf, iou=0.6, verbose=False, max_det=150,
                               device=self.device)[0]
        self.last_seconds = time.time() - t0
        if r.keypoints is None or len(r.boxes) == 0:
            return np.zeros((0, 2, 2)), np.zeros(0, int), np.zeros(0)
        kp = r.keypoints.xy.cpu().numpy() + [x0, y0]
        kp = rot_pts(kp.reshape(-1, 2), (4 - k) % 4, w2, h2).reshape(-1, 2, 2)
        return kp, r.boxes.cls.cpu().numpy().astype(int), r.boxes.conf.cpu().numpy()

    def posterior(self, bgr, corners, f):
        """(64, 13) [empty, white P N B R Q K, black p n b r q k] per square (a1 = 0), from the base points."""
        kp, cls, cf = self.detect(bgr, corners, f)
        return posterior_from(self.C, corners, kp, cls, cf)


def occupied(conf):
    """P(a piece on the square) from the strongest confidence of a read whose base point is in it (hand-set, see OCC_MID)."""
    return 1.0 / (1.0 + np.exp(-OCC_SLOPE * (np.asarray(conf, float) - OCC_MID)))


def posterior_from(C, corners, kp, cls, cf):
    post = np.zeros((64, 13))
    post[:, 0] = 1.0 - EMPTY
    post[:, 1:] = EMPTY / 12
    if len(cf) == 0:
        return post
    B = C.to_board(C.img_to_board(corners), kp[:, 0])
    occ, hist = np.zeros(64), np.zeros((64, 12))
    for (X, Yb), c, s in zip(B, cls, cf):
        if 0 <= X < 8 and 0 <= Yb < 8:
            q = int(Yb) * 8 + int(X)
            occ[q] = max(occ[q], s)
            hist[q, c] += s
    for q in np.flatnonzero(occ):
        o = float(np.clip(occupied(occ[q]), EMPTY, 1.0 - EMPTY))
        p = (1.0 - FLOOR) * hist[q] / hist[q].sum() + FLOOR / 12
        post[q, 0], post[q, 1:] = 1.0 - o, o * p
    return post


class PiecePoseRecogniser:
    """Drop-in for recogniser.PieceRecogniser: frame (RGB, raw camera pixels) + corners -> (64, 13) probabilities."""

    def __init__(self, pp: PiecePose, f: float):
        self.pp, self.f = pp, float(f)

    @property
    def last_seconds(self):
        return self.pp.last_seconds

    @classmethod
    def from_config(cls, cfg):
        r = dict(getattr(cfg, "recogniser", None) or {})
        cam = _overhead(cfg)
        return cls(PiecePose(r.get("weights"), r.get("device", "cpu"), int(r.get("imgsz", 800))), cam.f)

    def posterior(self, rgb, corners, f=None):
        bgr = np.ascontiguousarray(np.asarray(rgb)[..., ::-1])
        return self.pp.posterior(bgr, np.asarray(corners, float), f or self.f)

    __call__ = posterior


def _overhead(cfg):
    from board_geometry import Camera
    d = json.load(open(cfg.extrinsics_overhead))
    d = next(c for c in d if c.get("name") == "overhead") if isinstance(d, list) else d
    return Camera.from_dict(d)


class BoardFrame:
    """The board's top surface from calib/board_model.json (no simulator needed): origin = outer corner of a1, x along the
    files (a -> h), y along the ranks (1 -> 8), heights along the board normal; mm. The rig's board is tilted (3 deg on
    the nov21 board, 7 to 20 mm across it), so heights are measured from this plane, not from a horizontal one."""

    def __init__(self, origin, files_dir, ranks_dir, normal, square_mm):
        self.o, self.S = np.asarray(origin, float), float(square_mm)
        n = np.asarray(normal, float)
        self.n = n / np.linalg.norm(n) * (1 if n[2] >= 0 else -1)
        x = np.asarray(files_dir, float)
        x = x - (x @ self.n) * self.n
        self.x = x / np.linalg.norm(x)
        y = np.asarray(ranks_dir, float)
        y = y - (y @ self.n) * self.n - (y @ self.x) * self.x
        self.y = y / np.linalg.norm(y)

    @classmethod
    def from_model(cls, bm):
        c = {k: np.asarray(v, float) for k, v in bm.corners_mm.items()}
        fd, rd = c["h1"] - c["a1"], c["a8"] - c["a1"]
        nm = getattr(bm, "normal", None)
        return cls(c["a1"], fd, rd, nm if nm is not None else np.cross(fd, rd), bm.square_mm)

    def hit(self, cam, uv, h=0.0):
        """Board (x, y) where the rays through pixels uv (n, 2) meet the plane h mm above the board top."""
        d = cam.rays(np.asarray(uv, float).reshape(-1, 2))
        o = cam.center
        s = ((self.o + h * self.n - o) @ self.n) / (d @ self.n)
        q = o[None] + s[:, None] * d - self.o
        return np.stack([q @ self.x, q @ self.y], 1)

    def robot(self, xy, h=0.0):
        xy = np.asarray(xy, float).reshape(-1, 2)
        return self.o + xy[:, :1] * self.x + xy[:, 1:2] * self.y + np.asarray(h, float).reshape(-1, 1) * self.n

    def square(self, xy):
        c, r = int(np.floor(xy[0] / self.S)), int(np.floor(xy[1] / self.S))
        return "abcdefgh"[c] + str(r + 1) if 0 <= c < 8 and 0 <= r < 8 else None

    def centre(self, name):
        return np.array([("abcdefgh".index(name[0]) + 0.5) * self.S, (int(name[1]) - 0.5) * self.S])


def pose_test(cam, F, base_px, top_px, h_mm, r_base, r_tip):
    """Physical test of one read against a piece of height h_mm (board frame F). Returns a dict: pose 'standing' | 'lying',
    unsure, xy (board mm: standing, the base centre; lying, the middle of the axis), res_standing / res_lying (mm at the
    piece: how far each hypothesis puts the top point from where the model saw it), axis_deg (0 = toward the h-file,
    90 = toward rank 8) and ends (board mm) for a lying piece."""
    def px_mm(P):
        return np.linalg.norm(P[0] - cam.center) / cam.f
    xs = F.hit(cam, base_px, 0.0)[0]
    P = F.robot(xs, h_mm)
    res_s = np.linalg.norm(cam.project(P)[0] - top_px) * px_mm(F.robot(xs, h_mm / 2))
    xb = F.hit(cam, base_px, r_base)[0]
    xt = F.hit(cam, top_px, r_tip)[0]
    v = xt - xb
    n = np.linalg.norm(v)
    u = v / n if n > 1e-6 else np.array([1.0, 0.0])
    tip = xb + u * np.sqrt(max(h_mm ** 2 - (r_base - r_tip) ** 2, 1.0))
    P = F.robot(tip, r_tip)
    res_l = np.linalg.norm(cam.project(P)[0] - top_px) * px_mm(P)
    tol = max(TOL[0], TOL[1] * h_mm)
    standing = res_s <= res_l
    out = dict(pose="standing" if standing else "lying", unsure=bool(min(res_s, res_l) > tol),
               res_standing=round(float(res_s), 1), res_lying=round(float(res_l), 1))
    if standing:
        out["xy"] = xs
    else:
        out["xy"] = (xb + tip) / 2
        out["axis_deg"] = round(float(np.degrees(np.arctan2(u[1], u[0]))), 1)
        out["ends"] = [np.round(xb, 1).tolist(), np.round(tip, 1).tolist()]
    return out


class PiecePoseReader:
    """BoardReader (board_reader.py) with PiecePose. A read is {square: {L, conf, xy_mm (robot frame), board_mm (board
    frame, from the a1 corner), offset_mm (from the square centre, along files / ranks), white, type, letter, pose, unsure}};
    `last_scene` keeps every piece of the last read, the ones off the board and lying ones included."""

    def __init__(self, cfg, grab, save_dir=None, pp: PiecePose | None = None):
        from board_geometry import load_board_model
        self.grab = grab
        bm = load_board_model(cfg.board_model)
        self.F = BoardFrame.from_model(bm)
        self.cam = _overhead(cfg)
        self.corners = np.array([bm.corners_mm[n] for n in ("a1", "h1", "h8", "a8")], float)
        self.prof = json.load(open(Path(cfg.board_model).parent / "piece_profiles.json"))["measured"]
        r = dict(getattr(cfg, "recogniser", None) or {})
        self.pp = pp or PiecePose(r.get("weights"), r.get("device", "cpu"), int(r.get("imgsz", 800)))
        self.thr, self.flip = 127.5, False
        self.frames = int(r.get("frames", 3))           # fresh grabs per live read (majority vote)
        self.save_dir, self.n = (Path(save_dir) if save_dir else None), 0
        self.last_scene = []

    def corners_px(self):
        return self.cam.project(self.corners)

    def scene(self, bgr):
        kp, cls, cf = self.pp.detect(bgr, self.corners_px(), self.cam.f)
        return self.scene_from(kp, cls, cf)

    def scene_from(self, kp, cls, cf):
        out = []
        for i in np.argsort(-np.asarray(cf)):
            t = TYPES[int(cls[i]) % 6]
            p = self.prof[t]
            g = pose_test(self.cam, self.F, kp[i, 0], kp[i, 1], p["h"] * 1000.0, float(p["r"][0]), float(min(p["r"][-1], 5.0)))
            sq = self.F.square(g["xy"])
            if sq is None and (cf[i] < OFF_CONF or g["unsure"]):
                continue                                    # clutter beside the board
            d = dict(square=sq, type=t, letter=LETTERS[int(cls[i])], white=bool(cls[i] < 6), conf=round(float(cf[i]), 2),
                     xy_mm=np.round(self.F.robot(g["xy"])[0, :2], 1).tolist(), board_mm=np.round(g["xy"], 1).tolist(),
                     **{k: v for k, v in g.items() if k != "xy"})
            if sq is not None:
                d["offset_mm"] = np.round(g["xy"] - self.F.centre(sq), 1).tolist()
            out.append(d)
        return out

    def read(self, img=None, rots=(None,), frames=None):
        """One read. From the live camera, `frames` (default self.frames) fresh grabs are read and a square counts only if
        most of them put a piece on it: a hand passing, a flicker on clutter or a one-frame misread drops out. Type and
        colour: confidence-weighted vote; pose: majority; conf: summed confidence / number of frames."""
        if img is not None:
            ims = [img]
        else:
            ims = [self.grab() for _ in range(frames or self.frames)]
            if self.save_dir is not None:
                import cv2
                self.save_dir.mkdir(parents=True, exist_ok=True)
                for im in ims:
                    self.n += 1
                    cv2.imwrite(str(self.save_dir / f"read_{self.n:03d}.jpg"), im)
        scenes = [self.scene(im) for im in ims]
        self.last_scene = scenes[-1]
        per = [self.squares(sc) for sc in scenes]
        if len(per) == 1:
            return per[0]
        seen = {}
        for sq in set().union(*per):
            hits = [p[sq] for p in per if sq in p]
            if 2 * len(hits) <= len(per):
                continue
            w = {}
            for h in hits:
                w[h["letter"]] = w.get(h["letter"], 0.0) + h["conf"]
            best = max(w, key=w.get)
            d = dict(max((h for h in hits if h["letter"] == best), key=lambda h: h["conf"]))
            d["pose"] = "lying" if 2 * sum(h["pose"] == "lying" for h in hits) > len(hits) else "standing"
            d["conf"] = round(sum(h["conf"] for h in hits) / len(per), 2)
            d["frames"] = len(hits)
            seen[sq] = d
        return seen

    def squares(self, scene):
        """{square: read} from one scene: one piece per square, a standing one first, then the most confident."""
        seen = {}
        for d in scene:
            sq = d["square"]
            if sq is None:
                continue
            if sq in seen and (seen[sq]["pose"] == "standing" or d["pose"] != "standing"):
                continue
            seen[sq] = dict(L=255.0 if d["white"] else 0.0, **{k: v for k, v in d.items() if k != "square"})
        return seen

    def more(self, seen):
        """`seen` plus another read, the more confident read per square."""
        out = dict(seen)
        for sq, o in self.read().items():
            if sq not in out or o["conf"] > out[sq]["conf"]:
                out[sq] = o
        return out

    def calibrate(self, board, seen):
        """On a KNOWN position: if most pieces read the opposite colour (the set's light side is the robot's 'black'),
        swap the colours from now on."""
        import chess
        agree = disagree = 0
        for n, s in seen.items():
            p = board.piece_at(chess.parse_square(n))
            if p is not None:
                if bool(p.color) == s["white"]:
                    agree += 1
                else:
                    disagree += 1
        if agree + disagree >= 4:
            self.flip = disagree > agree

    def white(self, s):
        return s["white"] != self.flip
