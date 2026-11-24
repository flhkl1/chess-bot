"""Find the pieces with Andrew's YOLO11s detector (release yolo11s-pieces-v1) in both fixed cameras, then place each one
in 3D with the calibrated cameras and the MEASURED piece sizes.

YOLO's boxes are tight on this rig, but its class names are not to be trusted here: it was trained on video frames and
photo sets, not on these pieces (2026-11-21, a white pawn came out as K 0.21 overhead and Q 0.32 from the side). So:
  - where: the box of a piece standing at (x, y) is predictable: project the measured solid of revolution
    (calib/piece_profiles.json, radius per 5 mm slice, height) into each camera and take its bounding box. (x, y) is
    fitted so the predicted boxes match the detected ones in BOTH cameras (the side camera fixes depth, the overhead one
    fixes the other axis). No empty-board reference, so lighting drift does not matter.
  - which type: YOLO's class from the SIDE camera (its viewing angle is close to the training videos': on the board
    crop it said Q 0.82 for the d5 queen) weighed against how well each measured profile's boxes fit. The overhead
    camera looks straight down, which YOLO never saw (it called the same queen N 0.86), so its vote counts little.
    The colour comes from YOLO's class (upper case = white).

Ultralytics (AGPL) lives outside the shared venv in .yolo_pkgs/ (`uv pip install --no-deps --target .yolo_pkgs
ultralytics ultralytics-thop`); the weights in weights/yolo11s-pieces-v1/ (`gh release download yolo11s-pieces-v1`).

  python ik_chess/real/yolo_pieces.py                # grab both cameras now, print the pieces, write runs/yolo_<time>/
  python ik_chess/real/yolo_pieces.py --frames DIR   # saved overhead.jpg / diagonal.jpg
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / ".yolo_pkgs"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.boardlayout import layout_from_board_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.find_pieces import VIEWS, grab  # noqa: E402
from board_geometry import Camera, load_board_model  # noqa: E402

WEIGHTS = ROOT / "weights" / "yolo11s-pieces-v1" / "yolo11s_detect_pieces.pt"
TYPES = {"p": "pawn", "n": "knight", "b": "bishop", "r": "rook", "q": "queen", "k": "king"}
VOTE_MM = {"diagonal": 2.0, "overhead": 0.3}     # a YOLO class at confidence c lowers that type's fit error by c * this
ROTS = (None, cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_180, cv2.ROTATE_90_COUNTERCLOCKWISE)


def rotate_pts(uv, rot, w, h):
    """Image points of the original (w x h) frame -> the frame rotated by `rot`."""
    u, v = uv[:, 0], uv[:, 1]
    if rot is None:
        return uv.copy()
    if rot == cv2.ROTATE_90_CLOCKWISE:
        return np.stack([h - 1 - v, u], 1)
    if rot == cv2.ROTATE_180:
        return np.stack([w - 1 - u, h - 1 - v], 1)
    return np.stack([v, w - 1 - u], 1)


def unrotate_pts(uv, rot, w, h):
    """Inverse of rotate_pts (w, h: the ORIGINAL frame size)."""
    u, v = uv[:, 0], uv[:, 1]
    if rot is None:
        return uv.copy()
    if rot == cv2.ROTATE_90_CLOCKWISE:
        return np.stack([v, h - 1 - u], 1)
    if rot == cv2.ROTATE_180:
        return np.stack([w - 1 - u, h - 1 - v], 1)
    return np.stack([w - 1 - v, u], 1)


class PieceFinder:
    def __init__(self, cfg, conf=0.15):
        from ultralytics import YOLO
        self.cfg = cfg
        root = Path(cfg.board_model).parent
        self.L = layout_from_board_model(load_board_model(cfg.board_model), cfg.robot_color, cfg.setup, cfg.arm)
        self.cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(cfg.extrinsics_overhead))}
        self.prof = json.load(open(root / "piece_profiles.json"))["measured"]
        self.det = YOLO(str(WEIGHTS))
        self.conf = conf
        self.top, self.S = self.L.board_top * 1000.0, self.L.square * 1000.0
        self.names = [f + r for r in "12345678" for f in "abcdefgh"]
        c = np.mean([self.L.square_xy(n) for n in ("a1", "h8")], 0) * 1000.0
        self.centre = np.array([c[0], c[1], self.top])
        self.rot = {v: self._upright(v) for v in VIEWS}
        # surface samples of each measured piece type: a ring per 5 mm slice, the slice's radius (piece frame, mm)
        ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        self.shape = {}
        for t, p in self.prof.items():
            pts = []
            for k, r in enumerate(p["r"]):
                for z in (5.0 * k, min(5.0 * k + 5.0, p["h"] * 1000.0)):
                    pts += [(r * np.cos(a), r * np.sin(a), z) for a in ang]
            pts.append((0.0, 0.0, p["h"] * 1000.0))
            self.shape[t] = np.array(pts)

    def _upright(self, v):
        """The rotation that makes world 'up' point up in the image (YOLO was trained on upright views): the side camera
        is mounted on its side."""
        p0, p1 = self.cams[v].project(np.array([self.centre, self.centre + [0, 0, 50.0]]))
        d = p1 - p0
        w, h = self.cfg.cam_size
        best = min(ROTS, key=lambda r: (lambda e: e[1] - e[0])(rotate_pts(np.array([p0, p0 + d]), r, w, h))[1]
                   / max(np.linalg.norm(d), 1e-9))
        return best

    def detect(self, v, img):
        """YOLO boxes in the ORIGINAL frame of view v: [(u0, v0, u1, v1, cls_name, conf)]. The board region is cropped
        (pieces up to 60 mm) so pieces are twice the size the full 1280 px frame gives at imgsz 640."""
        h, w = img.shape[:2]
        rot = self.rot[v]
        corners = []
        for n in ("a1", "h1", "h8", "a8"):
            c = self.L.square_xy(n) * 1000.0
            for z in (0.0, 60.0):
                corners.append([c[0], c[1], self.top + z])
        ruv = rotate_pts(self.cams[v].project(np.array(corners)), rot, w, h)
        im = cv2.rotate(img, rot) if rot is not None else img
        H, W = im.shape[:2]
        m = 0.15 * (ruv.max(0) - ruv.min(0)).max()        # the corner squares' centres + a square and a bit
        x0, y0 = np.maximum(ruv.min(0) - m, 0).astype(int)
        x1, y1 = np.minimum(ruv.max(0) + m, [W, H]).astype(int)
        crop = im[y0:y1, x0:x1]
        # class-agnostic NMS: YOLO is unsure of the type on these pieces, and per-class NMS kept one box per guess
        # (the d5 queen came out as Q 0.68 + K 0.52 overhead, IoU 0.94), which find() then paired into two pieces
        r = self.det.predict(crop, imgsz=640, conf=self.conf, agnostic_nms=True, verbose=False)[0]
        out = []
        for b, c, p in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy()):
            q = unrotate_pts(np.array([[b[0] + x0, b[1] + y0], [b[2] + x0, b[3] + y0]]), rot, w, h)
            out.append((*q.min(0), *q.max(0), r.names[int(c)], float(p)))
        return out

    def pred_box(self, v, xy, t):
        P = self.shape[t] + [xy[0], xy[1], self.top]
        uv = self.cams[v].project(P)
        return np.array([*uv.min(0), *uv.max(0)])

    def _px_mm(self, v, xy):
        return np.linalg.norm(np.array([xy[0], xy[1], self.top + 15]) - self.cams[v].center) / self.cams[v].f

    def fit(self, boxes, t, seed):
        """(x, y) of a piece of type t whose predicted boxes best match `boxes` {view: (u0, v0, u1, v1)};
        returns (xy, rms edge error in mm at the piece)."""
        def cost(xy):
            e = []
            for v, b in boxes.items():
                e += list((self.pred_box(v, xy, t) - np.asarray(b[:4])) * self._px_mm(v, xy))
            return float(np.mean(np.square(e)))
        xy, best = np.array(seed, float), cost(seed)
        for step in (8.0, 4.0, 2.0, 1.0, 0.5, 0.25):
            improved = True
            while improved:
                improved = False
                for d in ((step, 0), (-step, 0), (0, step), (0, -step)):
                    c = cost(xy + d)
                    if c < best:
                        xy, best, improved = xy + d, c, True
        return xy, float(np.sqrt(best))

    def _ground_xy(self, v, box):
        """Rough (x, y): the box's bottom-centre ray meets the board plane (start for the fit)."""
        cam = self.cams[v]
        uv = np.array([[(box[0] + box[2]) / 2, box[3] - 0.15 * (box[3] - box[1])]])
        d = cam.rays(uv)[0]
        o = cam.center
        s = (self.top - o[2]) / d[2]
        return (o + s * d)[:2]

    def find(self, imgs):
        """imgs {view: BGR frame} -> list of pieces (dicts), plus the raw detections per view."""
        dets = {v: self.detect(v, imgs[v]) for v in VIEWS}
        pieces = []
        used = set()
        for bo in sorted(dets["overhead"], key=lambda d: -d[5]):
            seed = self._ground_xy("overhead", bo)
            best = None
            for j, bd in enumerate(dets["diagonal"]):
                if j in used:
                    continue
                for t in self.prof:
                    xy, rms = self.fit({"overhead": bo, "diagonal": bd}, t, seed)
                    if best is None or rms < best[0]:
                        best = (rms, j, t, xy)
            if best is None or best[0] > 6.0:           # seen by one camera only (or no consistent partner)
                continue
            j = best[1]
            used.add(j)
            bd = dets["diagonal"][j]
            fits = {t: self.fit({"overhead": bo, "diagonal": bd}, t, best[3]) for t in self.prof}
            score = {t: f[1] for t, f in fits.items()}
            for v, d in (("overhead", bo), ("diagonal", bd)):
                score[TYPES[d[4].lower()]] -= VOTE_MM[v] * d[5]
            t = min(score, key=score.get)
            xy, rms = fits[t]
            white = sum(d[5] for d in (bo, bd) if d[4].isupper()) >= sum(d[5] for d in (bo, bd) if d[4].islower())
            sq = self.L.square_of_xy(xy / 1000.0)
            off = xy - self.L.square_xy(sq) * 1000.0 if sq else np.array([np.nan, np.nan])
            pieces.append(dict(square=sq, piece=t, colour="white" if white else "black",
                               centre_mm=[round(float(xy[0]), 1), round(float(xy[1]), 1)],
                               offset_mm=[round(float(off[0]), 1), round(float(off[1]), 1)],
                               box_fit_rms_mm=round(rms, 2),
                               fit_rms_mm={k: round(f[1], 2) for k, f in fits.items()},
                               score={k: round(x, 2) for k, x in score.items()},
                               yolo={"overhead": [bo[4], round(bo[5], 2)], "diagonal": [bd[4], round(bd[5], 2)]}))
        return pieces, dets

    def overlay(self, imgs, pieces, dets, out: Path):
        for v in VIEWS:
            vis = imgs[v].copy()
            for d in dets[v]:
                cv2.rectangle(vis, (int(d[0]), int(d[1])), (int(d[2]), int(d[3])), (255, 128, 0), 1)
                cv2.putText(vis, f"yolo {d[4]} {d[5]:.2f}", (int(d[0]), int(d[1]) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (255, 128, 0), 1)
            for p in pieces:
                b = self.pred_box(v, p["centre_mm"], p["piece"]).astype(int)
                cv2.rectangle(vis, tuple(b[:2]), tuple(b[2:]), (0, 255, 0), 1)
                c = p["centre_mm"]
                base, tip = self.cams[v].project(np.array([[c[0], c[1], self.top],
                                                           [c[0], c[1], self.top + self.prof[p["piece"]]["h"] * 1000]]))
                cv2.line(vis, tuple(base.astype(int)), tuple(tip.astype(int)), (0, 255, 0), 1)
                cv2.putText(vis, f"{p['colour'][0]}{p['piece']} {p['square']}", (int(b[2]) + 4, int(b[1]) + 12),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            for n in self.names:                       # square centres, to judge the offset by eye
                c = self.L.square_xy(n) * 1000.0
                u = self.cams[v].project(np.array([[c[0], c[1], self.top]]))[0]
                cv2.circle(vis, tuple(u.astype(int)), 2, (0, 0, 255), -1)
            cv2.imwrite(str(out / f"yolo_{v}.jpg"), vis)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--frames", default=None, help="saved frames to analyse instead of grabbing")
    ap.add_argument("--conf", type=float, default=0.15)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    cfg = Config.load(a.config)
    out = Path(a.out or Path("runs") / f"yolo_{time.strftime('%Y%m%d_%H%M%S')}")
    if a.frames:
        src = Path(a.frames)
    else:
        grab(cfg, out)
        src = out
    imgs = {v: cv2.imread(str(src / f"{v}.jpg")) for v in VIEWS}
    pf = PieceFinder(cfg, a.conf)
    pieces, dets = pf.find(imgs)
    out.mkdir(parents=True, exist_ok=True)
    (out / "pieces.json").write_text(json.dumps(pieces, indent=1))
    pf.overlay(imgs, pieces, dets, out)
    for v in VIEWS:
        print(f"  {v}: {len(dets[v])} YOLO boxes " + ", ".join(f"{d[4]} {d[5]:.2f}" for d in dets[v]))
    for p in pieces:
        alt = sorted(p["score"], key=p["score"].get)[1]
        print(f"{p['colour']} {p['piece']} on {p['square']}: {abs(p['offset_mm'][0]):.1f} / {abs(p['offset_mm'][1]):.1f} mm "
              f"off the square centre (x / y); boxes fit to {p['box_fit_rms_mm']} mm; YOLO overhead "
              f"{'/'.join(map(str, p['yolo']['overhead']))}, side {'/'.join(map(str, p['yolo']['diagonal']))}; "
              f"type margin {p['score'][alt] - p['score'][p['piece']]:.2f} mm (next: {alt})")
    if not pieces:
        print("no piece found in both cameras")
    print("wrote", out)


if __name__ == "__main__":
    main()
