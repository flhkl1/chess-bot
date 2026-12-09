"""Training data for the board-corner model: images and the inner corners of the board in them (where four squares meet).

Two sources:
  synth: wrist-camera renders (render_wrist.py). Exact corner positions; a corner the camera cannot see (a piece in front) is a negative.
  real:  labelled photos of real boards (dataset/manifests/combined_*.jsonl: phone photos, broadcast frames, a robot camera). Only the
         four outer corners are labelled; the 49 inner corners follow from them exactly (the board is a plane, these lenses barely
         distort). Where a piece may cover a corner (inside the box of any piece, from the square labels and a camera estimated from the
         corners, enlarged by 15%) the corner is IGNORED: no loss either way.
Every sample goes through the same augmentation (augment below); the model only ever sees its output:
  geometry: any rotation (the wrist camera rolls), mirror, scale so that a square spans 14 to 140 px (log-uniform), perspective jitter;
  things fixed to the camera, drawn after the geometry: gripper-jaw shapes from the bottom edge, cables, hands, blocks;
  light and sensor: colour and contrast, glare spots (a corner under a saturated spot is ignored), shadows, motion and focus blur,
  noise, low resolution, JPEG.
Targets at 1/4 of the input size: a heatmap (a small Gaussian on each visible corner), the sub-pixel offset of each corner inside its
cell, and a weight map (0 around ignored corners).
"""
import json
import math
import os
import random
import sys

import cv2
import numpy as np

OUT_W, OUT_H, STRIDE = 512, 288, 4
OFFBOARD_IGNORE = {"chessred2k"}
JAWS = []  # real jaw cutouts (RGBA), see load_jaws


def load_jaws(d):
    import glob
    JAWS[:] = [cv2.imread(f, cv2.IMREAD_UNCHANGED) for f in sorted(glob.glob(os.path.join(d, "jaw_*.png")))]
    return len(JAWS)  # its room has a black-and-white checkered floor, whose crossings are not labelled
SIGMA = 1.0  # heatmap Gaussian, in cells


def synth_items(dirs):
    out = []
    for d in dirs:
        p = os.path.join(d, "labels.jsonl")
        if not os.path.exists(p):
            continue
        for l in open(p):
            r = json.loads(l)
            c = np.array(r["corners"], float).reshape(-1, 6)
            out.append({"img": os.path.join(d, "img", f"{r['id']:06d}.jpg"), "kind": "synth", "height": r.get("height"),
                        "pos": c[c[:, 4] == 1][:, 2:4].tolist(), "ign": [], "all": c[:, 2:4].tolist()})
    return out


def prep_real(manifest, root, cache, ycommon_dir, max_side=1024, limit=None, seed=0):
    """Resize the labelled photos into `cache` and write their corner labels (items.jsonl). Returns the items."""
    sys.path.insert(0, ycommon_dir)
    import ycommon as Y

    os.makedirs(os.path.join(cache, "img"), exist_ok=True)
    rows = [json.loads(l) for l in open(manifest)]
    rows = [r for r in rows if r.get("corners") is not None and r.get("labels") is not None and min(r["labels"]) >= 0
            and os.path.exists(os.path.join(root, r["path"]))]
    if limit:
        random.Random(seed).shuffle(rows)
        rows = rows[:limit]
    ij = np.array([[i, j] for i in range(1, 8) for j in range(1, 8)], np.float32)
    items = []
    for n, r in enumerate(rows):
        im = cv2.imread(os.path.join(root, r["path"]))
        if im is None:
            continue
        H0, W0 = im.shape[:2]
        corners = np.asarray(r["corners"], np.float32)
        Hm = cv2.getPerspectiveTransform(Y.OUTER, corners)
        inner = cv2.perspectiveTransform(ij.reshape(-1, 1, 2), Hm).reshape(-1, 2)
        try:
            cam = Y.camera(corners, W0, H0, r.get("f"))
            boxes = [b for _, _, b in Y.board_boxes(cam, np.asarray(r["labels"], int))]
        except Exception:  # noqa: BLE001
            continue
        ign = np.zeros(len(inner), bool)
        for x0, y0, x1, y1 in boxes:
            mx, my = 0.075 * (x1 - x0), 0.075 * (y1 - y0)
            ign |= (inner[:, 0] > x0 - mx) & (inner[:, 0] < x1 + mx) & (inner[:, 1] > y0 - my) & (inner[:, 1] < y1 + my)
        s = min(1.0, max_side / max(H0, W0))
        if s < 1:
            im = cv2.resize(im, (round(W0 * s), round(H0 * s)), interpolation=cv2.INTER_AREA)
        name = f"{n:06d}.jpg"
        cv2.imwrite(os.path.join(cache, "img", name), im, [cv2.IMWRITE_JPEG_QUALITY, 93])
        inner *= s
        items.append({"img": os.path.abspath(os.path.join(cache, "img", name)), "kind": "real", "src": r["source"], "path": r["path"],
                      "pos": inner[~ign].round(3).tolist(), "ign": inner[ign].round(3).tolist(), "all": inner.round(3).tolist(),
                      "quad": (corners * s).round(3).tolist()})
    with open(os.path.join(cache, "items.jsonl"), "w") as f:
        for it in items:
            f.write(json.dumps(it) + "\n")
    return items


def load_items(path):
    return [json.loads(l) for l in open(path)]


def _square_px(pts):
    p = np.asarray(pts, float)
    if len(p) < 2:
        return None
    d = np.linalg.norm(p[:, None] - p[None], axis=2)
    d[d < 1e-6] = 1e9
    return float(np.median(d.min(1)))


def _tf(M, p):
    p = np.asarray(p, np.float64).reshape(-1, 2)
    if not len(p):
        return p
    return cv2.perspectiveTransform(p.reshape(-1, 1, 2), M).reshape(-1, 2)


def _inside(p, w, h, m=0.0):
    return (p[:, 0] >= m) & (p[:, 0] < w - m) & (p[:, 1] >= m) & (p[:, 1] < h - m) if len(p) else np.zeros(0, bool)


def _poly_mask(h, w, polys):
    m = np.zeros((h, w), np.uint8)
    for p in polys:
        cv2.fillPoly(m, [np.round(p).astype(np.int32)], 255)
    return m


def _jaws(r, w, h):
    """One or two gripper-jaw-like shapes rising from the bottom edge (fixed to the camera, like the real jaws), with their colours."""
    out = []
    n = 2 if r.random() < 0.75 else 1
    xc = r.uniform(0.3, 0.7) * w
    gap = r.uniform(0.05, 0.3) * w
    for k in range(n):
        cx = xc + (k - (n - 1) / 2) * gap + r.uniform(-0.03, 0.03) * w
        bw, tw = r.uniform(0.12, 0.3) * w, r.uniform(0.04, 0.15) * w
        top = r.uniform(0.45, 0.85) * h
        lean = r.uniform(-0.12, 0.12) * w
        poly = np.array([[cx - bw / 2, h + 2], [cx + bw / 2, h + 2], [cx + lean + tw / 2, top], [cx + lean - tw / 2, top]])
        u = r.random()
        if u < 0.4:
            col = [r.uniform(170, 245)] * 3  # white / grey plastic
        elif u < 0.75:
            col = [r.uniform(10, 60), r.uniform(80, 150), r.uniform(200, 255)]  # orange pad (BGR)
        elif u < 0.9:
            col = [r.uniform(10, 50)] * 3
        else:
            col = [r.uniform(0, 255) for _ in range(3)]
        out.append((poly, np.array(col)))
    return out


def split_flat(img, pos, ign, allp):
    """A corner with no contrast around it (washed out by glare, too dark) cannot be seen: it moves from visible to ignored."""
    pos, ign = np.asarray(pos, float).reshape(-1, 2), np.asarray(ign, float).reshape(-1, 2)
    if not len(pos):
        return pos, ign
    sq = _square_px(allp) or 40.0
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    rad = max(2, int(round(0.12 * sq)))
    flat = np.zeros(len(pos), bool)
    for k, (x, y) in enumerate(pos):
        x0, y0 = int(x) - rad, int(y) - rad
        q = g[max(0, y0):y0 + 2 * rad + 1, max(0, x0):x0 + 2 * rad + 1]
        flat[k] = q.size == 0 or int(q.max()) - int(q.min()) < 25
    return pos[~flat], np.vstack([ign, pos[flat]])


def augment(img, pos, ign, allp, r, kind, quad=None):
    """Returns the augmented image (OUT_H, OUT_W, 3) uint8, visible corners (n, 2), ignored corners (m, 2), and an ignore mask
    (OUT_H, OUT_W) uint8 or None: no loss there (with `quad`, the board's outer corners: everything more than a square outside it)."""
    h0, w0 = img.shape[:2]
    pos, ign, allp = (np.asarray(x, float).reshape(-1, 2) for x in (pos, ign, allp))
    sq = _square_px(allp) or 40.0
    pos, ign = split_flat(img, pos, ign, allp)
    # --- geometry: source -> output homography. A wrist frame is never mostly border, so of up to 6 draws the first that keeps 85% of the
    # output inside the source image is used (else the best one). A real photo is enlarged at most 2x (its labelled corners are hand-placed).
    pool = np.vstack([pos, ign]) if len(pos) + len(ign) else allp
    best = None
    for _try in range(6):
        if kind == "synth" and r.random() < 0.6:
            s = r.uniform(0.75, 1.35) * OUT_W / w0
        else:
            s = math.exp(r.uniform(math.log(14), math.log(140))) / sq
        if kind == "real":
            s = min(s, 2.0)
        ang = r.uniform(-math.pi, math.pi) if r.random() < 0.6 else math.radians(r.gauss(0, 10))
        if len(pool) and r.random() < 0.85:
            c = pool[r.randrange(len(pool))] + np.array([r.gauss(0, 1), r.gauss(0, 1)]) * sq
        else:
            c = np.array([r.uniform(0, w0), r.uniform(0, h0)])
        ca, sa = math.cos(ang) * s, math.sin(ang) * s
        flip = -1.0 if r.random() < 0.5 else 1.0
        A = np.array([[ca * flip, -sa, 0], [sa * flip, ca, 0], [0, 0, 1.0]])
        T0 = np.array([[1, 0, -c[0]], [0, 1, -c[1]], [0, 0, 1.0]])
        T1 = np.array([[1, 0, OUT_W / 2], [0, 1, OUT_H / 2], [0, 0, 1.0]])
        M = T1 @ A @ T0
        if r.random() < 0.6:  # perspective jitter: move the output's corners
            src = np.array([[0, 0], [OUT_W, 0], [OUT_W, OUT_H], [0, OUT_H]], np.float32)
            dst = src + np.array([[r.uniform(-1, 1) * 0.08 * OUT_W, r.uniform(-1, 1) * 0.08 * OUT_H] for _ in range(4)], np.float32)
            M = cv2.getPerspectiveTransform(src, dst).astype(np.float64) @ M
        g = np.stack(np.meshgrid(np.linspace(0, OUT_W, 16), np.linspace(0, OUT_H, 9)), -1).reshape(-1, 2)
        q = _tf(np.linalg.inv(M), g)
        cover = float(_inside(q, w0, h0).mean())
        if best is None or cover > best[0]:
            best = (cover, M, s)
        if cover >= 0.85:
            break
    _, M, s = best
    border = [r.randint(0, 255)] * 3 if r.random() < 0.5 else [0, 0, 0]
    out = cv2.warpPerspective(img, M, (OUT_W, OUT_H), flags=cv2.INTER_LINEAR if s > 0.7 else cv2.INTER_AREA, borderMode=cv2.BORDER_CONSTANT, borderValue=border)
    valid = cv2.warpPerspective(np.full((h0, w0), 255, np.uint8), M, (OUT_W, OUT_H), flags=cv2.INTER_NEAREST)
    P, I = _tf(M, pos), _tf(M, ign)
    P, I = P[_inside(P, OUT_W, OUT_H, 1)], I[_inside(I, OUT_W, OUT_H, 1)]
    if len(P):  # a corner near the edge of the source image (border fill beyond it) is not a clean corner: ignore it
        keep = cv2.erode(valid, np.ones((7, 7), np.uint8))[P[:, 1].astype(int), P[:, 0].astype(int)] > 0
        I, P = np.vstack([I, P[~keep]]), P[keep]
    region = None
    if quad is not None:
        q = np.asarray(quad, float).reshape(4, 2)
        q = q.mean(0) + (q - q.mean(0)) * 1.25  # one square beyond each side of the playing area
        inside = _poly_mask(OUT_H, OUT_W, [_tf(M, q)])
        region = (inside == 0).astype(np.uint8)
    out = out.astype(np.float32)
    hidden = np.zeros((OUT_H, OUT_W), np.uint8)
    # --- things fixed to the camera
    if r.random() < 0.5 and JAWS and r.random() < 0.6:  # a real jaw cutout (RGBA, 640 x 360 camera frame), bottom edge on the bottom edge
        j = JAWS[r.randrange(len(JAWS))]
        sj = r.uniform(0.7, 1.1) * OUT_W / j.shape[1] * 1.25
        jw, jh = int(j.shape[1] * sj), int(j.shape[0] * sj)
        js = cv2.resize(j, (jw, jh), interpolation=cv2.INTER_AREA).astype(np.float32)
        if r.random() < 0.5:
            js = js[:, ::-1]
        x0 = int(OUT_W / 2 - jw / 2 + r.uniform(-0.15, 0.15) * OUT_W)
        y0 = OUT_H - jh + int(r.uniform(0, 0.12) * jh)
        xa, ya, xb, yb = max(0, x0), max(0, y0), min(OUT_W, x0 + jw), min(OUT_H, y0 + jh)
        if xb > xa and yb > ya:
            patch = js[ya - y0:yb - y0, xa - x0:xb - x0]
            al = patch[..., 3:4] / 255.0
            col = patch[..., :3] * r.uniform(0.7, 1.3) * np.array([r.uniform(0.9, 1.1) for _ in range(3)])
            out[ya:yb, xa:xb] = out[ya:yb, xa:xb] * (1 - al) + np.clip(col, 0, 255) * al
            hidden[ya:yb, xa:xb] |= (al[..., 0] > 0.3).astype(np.uint8)
    elif r.random() < 0.5:
        for poly, col in _jaws(r, OUT_W, OUT_H):
            m = _poly_mask(OUT_H, OUT_W, [poly]).astype(bool)
            shade = np.linspace(r.uniform(0.6, 1.0), r.uniform(0.9, 1.3), OUT_H)[:, None, None]
            out[m] = np.clip(col[None, :] * shade.repeat(OUT_W, 1)[m] + np.random.normal(0, 6, (m.sum(), 3)), 0, 255)
            hidden[m] = 1
    if r.random() < 0.15:  # cables
        for _ in range(r.randint(1, 2)):
            pts = np.array([[r.uniform(-0.1, 1.1) * OUT_W, r.uniform(-0.1, 1.1) * OUT_H] for _ in range(4)])
            t = np.linspace(0, 1, 30)[:, None]
            bez = (1 - t) ** 3 * pts[0] + 3 * (1 - t) ** 2 * t * pts[1] + 3 * (1 - t) * t ** 2 * pts[2] + t ** 3 * pts[3]
            m = np.zeros((OUT_H, OUT_W), np.uint8)
            cv2.polylines(m, [bez.astype(np.int32)], False, 255, r.randint(3, 16))
            col = np.array([r.uniform(0, 60)] * 3 if r.random() < 0.6 else [r.uniform(0, 255) for _ in range(3)])
            out[m > 0] = col
            hidden |= (m > 0).astype(np.uint8)
    if r.random() < 0.12:  # a hand
        m = np.zeros((OUT_H, OUT_W), np.uint8)
        x, y = r.uniform(0, OUT_W), r.uniform(0, OUT_H)
        for _ in range(r.randint(2, 5)):
            cv2.ellipse(m, (int(x), int(y)), (r.randint(20, 90), r.randint(15, 50)), r.uniform(0, 180), 0, 360, 255, -1)
            x, y = x + r.uniform(-60, 60), y + r.uniform(-60, 60)
        skin = np.array([r.uniform(90, 170), r.uniform(120, 190), r.uniform(170, 240)])
        out[m > 0] = skin
        hidden |= (m > 0).astype(np.uint8)
    if r.random() < 0.1:  # a block
        x0, y0 = r.uniform(-50, OUT_W), r.uniform(-50, OUT_H)
        p = np.array([[x0, y0], [x0 + r.uniform(30, 200), y0], [x0 + r.uniform(30, 200), y0 + r.uniform(30, 150)], [x0, y0 + r.uniform(30, 150)]])
        m = _poly_mask(OUT_H, OUT_W, [p]).astype(bool)
        out[m] = [r.uniform(0, 255) for _ in range(3)]
        hidden[m] = 1
    if len(P):  # a corner under (or right at the edge of) something drawn over it is gone
        near = cv2.dilate(hidden, np.ones((5, 5), np.uint8))[P[:, 1].astype(int), P[:, 0].astype(int)] > 0
        P = P[~near]
    # --- light
    if r.random() < 0.8:
        out = out * r.uniform(0.55, 1.4) + r.uniform(-35, 35)
        out = out * np.array([r.uniform(0.85, 1.15) for _ in range(3)])
    if r.random() < 0.3:  # contrast
        m = out.mean()
        out = (out - m) * r.uniform(0.5, 1.3) + m
    if r.random() < 0.25:  # shadow
        m = np.zeros((OUT_H, OUT_W), np.float32)
        p = np.array([[r.uniform(-100, OUT_W + 100), r.uniform(-100, OUT_H + 100)] for _ in range(r.randint(3, 6))])
        cv2.fillPoly(m, [cv2.convexHull(p.astype(np.int32))], 1.0)
        m = cv2.GaussianBlur(m, (0, 0), r.uniform(3, 25))
        out = out * (1 - r.uniform(0.3, 0.7) * m[..., None])
    sat = np.zeros((OUT_H, OUT_W), np.float32)
    if r.random() < 0.2:  # glare
        for _ in range(r.randint(1, 2)):
            m = np.zeros((OUT_H, OUT_W), np.float32)
            cv2.ellipse(m, (int(r.uniform(0, OUT_W)), int(r.uniform(0, OUT_H))), (r.randint(5, 45), r.randint(4, 30)), r.uniform(0, 180), 0, 360, 1.0, -1)
            m = cv2.GaussianBlur(m, (0, 0), r.uniform(2, 10)) * r.uniform(0.5, 1.6)
            out = out + 255 * m[..., None]
            sat = np.maximum(sat, m)
    out = np.clip(out, 0, 255)
    if len(P):
        g = sat[P[:, 1].astype(int), P[:, 0].astype(int)] > 0.6
        I, P = np.vstack([I, P[g]]), P[~g]
    if r.random() < 0.06:
        out = np.repeat(out.mean(2, keepdims=True), 3, 2)
    elif r.random() < 0.15:  # red and blue exchanged (a capture path that mixes up RGB and BGR; seen in the robot's stills)
        out = out[:, :, ::-1]
    out = out.astype(np.uint8)
    # --- sensor
    u = r.random()
    if u < 0.3:  # motion blur
        L = r.randint(3, 15)
        k = np.zeros((L, L), np.float32)
        k[L // 2] = 1.0
        k = cv2.warpAffine(k, cv2.getRotationMatrix2D((L / 2 - 0.5, L / 2 - 0.5), r.uniform(0, 180), 1.0), (L, L))
        out = cv2.filter2D(out, -1, k / max(k.sum(), 1e-6))
    elif u < 0.5:
        out = cv2.GaussianBlur(out, (0, 0), r.uniform(0.6, 2.5))
    if r.random() < 0.25:  # low resolution
        f = r.uniform(0.35, 0.75)
        out = cv2.resize(cv2.resize(out, None, fx=f, fy=f, interpolation=cv2.INTER_AREA), (OUT_W, OUT_H), interpolation=cv2.INTER_LINEAR)
    if r.random() < 0.4:
        out = np.clip(out.astype(np.float32) + np.random.normal(0, r.uniform(2, 10), out.shape), 0, 255).astype(np.uint8)
    if r.random() < 0.5:
        out = cv2.imdecode(cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, r.randint(30, 95)])[1], cv2.IMREAD_COLOR)
    return out, P, I, region


def targets(P, I, region=None):
    hh, ww = OUT_H // STRIDE, OUT_W // STRIDE
    heat = np.zeros((hh, ww), np.float32)
    off = np.zeros((2, hh, ww), np.float32)
    offm = np.zeros((hh, ww), np.float32)
    wgt = np.ones((hh, ww), np.float32)
    yy, xx = np.mgrid[0:hh, 0:ww]
    for x, y in I:
        cx, cy = x / STRIDE - 0.5, y / STRIDE - 0.5
        wgt[(xx - cx) ** 2 + (yy - cy) ** 2 <= 2.5 ** 2] = 0.0
    for x, y in P:
        cx, cy = x / STRIDE - 0.5, y / STRIDE - 0.5
        heat = np.maximum(heat, np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * SIGMA ** 2)))
        ix, iy = int(round(cx)), int(round(cy))
        if 0 <= ix < ww and 0 <= iy < hh:
            heat[iy, ix] = 1.0
            off[:, iy, ix] = (cx - ix, cy - iy)
            offm[iy, ix] = 1.0
            wgt[iy, ix] = 1.0
    if region is not None:
        r4 = cv2.resize(cv2.dilate(region, np.ones((STRIDE, STRIDE), np.uint8)), (ww, hh), interpolation=cv2.INTER_NEAREST)
        wgt[(r4 > 0) & (heat < 0.5)] = 0.0
    return heat, off, offm, wgt


class CornerSet:
    """Items from several sources drawn with fixed shares per epoch (e.g. synth 3 : real 1), each sample freshly augmented."""

    def __init__(self, groups, shares, n, seed=0):
        self.groups, self.n, self.seed = groups, n, seed
        w = np.array(shares, float)
        self.p = w / w.sum()
        self.epoch = 0

    def __len__(self):
        return self.n

    def __getitem__(self, k):
        r = random.Random(hash((self.seed, self.epoch, k)) & 0xFFFFFFFF)
        np.random.seed(r.randrange(2 ** 31))
        g = self.groups[int(np.searchsorted(np.cumsum(self.p), r.random() * 0.999999))]
        it = g[r.randrange(len(g))]
        img = cv2.imread(it["img"])
        im, P, I, region = augment(img, it["pos"], it["ign"], it["all"], r, it["kind"], it.get("quad") if it.get("src") in OFFBOARD_IGNORE else None)
        heat, off, offm, wgt = targets(P, I, region)
        x = im[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
        return x, heat[None], off, offm[None], wgt[None]
