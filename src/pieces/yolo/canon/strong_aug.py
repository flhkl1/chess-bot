"""Strong augmentation for PiecePose v1, added on top of the Ultralytics training pipeline.

install() wraps YOLODataset.build_transforms: on training datasets one more transform (StrongAug) runs on every image right before the tensor
formatting step, so after mosaic / mixup / affine / HSV / flip, and also in the last epochs when mosaic is switched off. Validation is untouched.

What it does to an image, each with its own probability:
  occluders  cables (curved strokes), arm-like bars reaching in from the border, blobs, in skin / white / black / grey / random colours.
             A piece whose box is covered by more than 60% loses its label, so the model is not asked to see through an arm.
  shadows    soft dark regions, as an arm or a lamp shade casts them
  glare      soft bright spots, as a lamp reflects on a glossy board
  tone       gamma, exposure, a colour cast (a warm lamp, a cold screen), sometimes grey
  blur       defocus or motion
  low res    down and up again (a board that fills a small part of a webcam frame)
  noise, JPEG

  python strong_aug.py IMAGE_DIR OUT.jpg [N=12]     a sheet of augmented copies (no labels), to look at the strength
"""
import math
import random
import sys

import cv2
import numpy as np

SKIN = [(140, 170, 225), (110, 140, 200), (80, 110, 170), (60, 80, 130), (170, 195, 235)]  # BGR
PLAIN = [(245, 245, 245), (20, 20, 20), (120, 120, 125), (40, 40, 200), (200, 120, 30), (30, 160, 230)]


def _colour():
    c = random.choice(SKIN if random.random() < 0.4 else PLAIN) if random.random() < 0.8 else tuple(random.randint(0, 255) for _ in range(3))
    return np.array(c, np.float32) * random.uniform(0.75, 1.1)


def _edge_point(w, h):
    s = random.randint(0, 3)
    return [(random.uniform(0, w), -20), (random.uniform(0, w), h + 20), (-20, random.uniform(0, h)), (w + 20, random.uniform(0, h))][s]


def occluders(img):
    """Returns (image, mask float 0..1 of what was painted)."""
    h, w = img.shape[:2]
    s = max(h, w) / 800.0
    mask = np.zeros((h, w), np.uint8)
    layer = np.zeros((h, w, 3), np.float32)
    for _ in range(random.choice([1, 1, 2, 3])):
        m = np.zeros((h, w), np.uint8)
        kind = random.random()
        if kind < 0.4:  # a cable: a smooth curve through three points
            p0, p2 = _edge_point(w, h), (random.uniform(0, w), random.uniform(0, h))
            p1 = (random.uniform(0, w), random.uniform(0, h))
            t = np.linspace(0, 1, 40)[:, None]
            pts = (1 - t) ** 2 * np.array(p0) + 2 * (1 - t) * t * np.array(p1) + t ** 2 * np.array(p2)
            cv2.polylines(m, [pts.astype(np.int32)], False, 255, int(random.uniform(4, 14) * s), cv2.LINE_AA)
        elif kind < 0.85:  # an arm: a thick bar from the border to somewhere inside, with a rounder end
            p0, p1 = _edge_point(w, h), (random.uniform(0.15, 0.85) * w, random.uniform(0.15, 0.85) * h)
            th = int(random.uniform(28, 85) * s)
            cv2.line(m, (int(p0[0]), int(p0[1])), (int(p1[0]), int(p1[1])), 255, th, cv2.LINE_AA)
            cv2.circle(m, (int(p1[0]), int(p1[1])), int(th * random.uniform(0.5, 0.8)), 255, -1, cv2.LINE_AA)
        else:  # a blob
            c = (int(random.uniform(0, w)), int(random.uniform(0, h)))
            cv2.ellipse(m, c, (int(random.uniform(25, 90) * s), int(random.uniform(25, 90) * s)), random.uniform(0, 180), 0, 360, 255, -1, cv2.LINE_AA)
        col = _colour()
        shade = cv2.GaussianBlur(np.random.rand(h // 16 + 1, w // 16 + 1).astype(np.float32), (0, 0), 1.5)
        shade = cv2.resize(shade, (w, h), interpolation=cv2.INTER_CUBIC) * 0.5 + 0.75
        layer[m > 0] = (col[None, :] * shade[m > 0][:, None])
        mask = np.maximum(mask, m)
    a = cv2.GaussianBlur(mask.astype(np.float32) / 255.0, (0, 0), random.uniform(0.8, 2.5))
    out = img.astype(np.float32) * (1 - a[..., None]) + layer * a[..., None]
    return np.clip(out, 0, 255).astype(np.uint8), a


def shadows(img):
    h, w = img.shape[:2]
    m = np.zeros((h, w), np.float32)
    for _ in range(random.choice([1, 1, 2])):
        pts = np.array([_edge_point(w, h), _edge_point(w, h), (random.uniform(0, w), random.uniform(0, h)), (random.uniform(0, w), random.uniform(0, h))], np.int32)
        k = np.zeros((h, w), np.float32)
        cv2.fillPoly(k, [cv2.convexHull(pts)], 1.0)
        m = np.maximum(m, k * random.uniform(0.25, 0.6))
    m = cv2.GaussianBlur(m, (0, 0), random.uniform(10, 50) * max(h, w) / 800.0)
    return np.clip(img.astype(np.float32) * (1 - m[..., None]), 0, 255).astype(np.uint8)


def glare(img):
    h, w = img.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    g = np.zeros((h, w), np.float32)
    for _ in range(random.choice([1, 1, 2, 3])):
        cx, cy, sg = random.uniform(0, w), random.uniform(0, h), random.uniform(12, 70) * max(h, w) / 800.0
        g = np.maximum(g, random.uniform(0.35, 0.95) * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * sg * sg)))
    tint = np.array([random.uniform(0.85, 1.0), random.uniform(0.9, 1.0), 1.0], np.float32) * 255
    x = img.astype(np.float32)
    return np.clip(x + (tint - x) * g[..., None], 0, 255).astype(np.uint8)


def tone(img):
    x = img.astype(np.float32) / 255.0
    x = x ** random.uniform(0.7, 1.9)
    if random.random() < 0.6:  # warm lamp
        gain = np.array([random.uniform(0.55, 0.95), random.uniform(0.8, 1.0), random.uniform(1.0, 1.15)], np.float32)
    else:
        gain = np.array([random.uniform(0.8, 1.2) for _ in range(3)], np.float32)
    x = x * gain * random.uniform(0.7, 1.35)
    if random.random() < 0.06:
        x = np.repeat(x.mean(2, keepdims=True), 3, 2)
    return (np.clip(x, 0, 1) * 255).astype(np.uint8)


def blur(img):
    if random.random() < 0.6:
        return cv2.GaussianBlur(img, (0, 0), random.uniform(0.5, 2.5))
    n = random.choice([5, 7, 9, 11, 15])
    k = np.zeros((n, n), np.float32)
    a = random.uniform(0, math.pi)
    c = (n - 1) / 2
    cv2.line(k, (int(round(c - c * math.cos(a))), int(round(c - c * math.sin(a)))), (int(round(c + c * math.cos(a))), int(round(c + c * math.sin(a)))), 1.0, 1)
    return cv2.filter2D(img, -1, k / max(k.sum(), 1e-6))


def low_res(img):
    h, w = img.shape[:2]
    f = random.uniform(0.35, 0.8)
    small = cv2.resize(img, (max(8, int(w * f)), max(8, int(h * f))), interpolation=cv2.INTER_AREA)
    return cv2.resize(small, (w, h), interpolation=random.choice([cv2.INTER_LINEAR, cv2.INTER_CUBIC, cv2.INTER_NEAREST]))


def noise(img):
    sd = random.uniform(2, 12)
    n = np.random.randn(*img.shape[:2], 1 if random.random() < 0.3 else 3).astype(np.float32) * sd
    return np.clip(img.astype(np.float32) + n, 0, 255).astype(np.uint8)


def jpeg(img):
    ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, random.randint(25, 80)])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR) if ok else img


P = {"occ": 0.35, "shadow": 0.3, "glare": 0.25, "tone": 0.5, "blur": 0.3, "low_res": 0.25, "noise": 0.35, "jpeg": 0.35}


def photometric(img, strength=1.0):
    for name, fn in (("shadow", shadows), ("glare", glare), ("tone", tone), ("blur", blur), ("low_res", low_res), ("noise", noise), ("jpeg", jpeg)):
        if random.random() < P[name] * strength:
            img = fn(img)
    return img


class StrongAug:
    """An Ultralytics transform: takes and returns the labels dict (img BGR uint8, instances, cls)."""

    def __init__(self, strength=1.0, cover=0.6):
        self.strength, self.cover = strength, cover

    def __call__(self, labels):
        img = np.ascontiguousarray(labels["img"])
        if random.random() < P["occ"] * self.strength:
            img, a = occluders(img)
            inst = labels.get("instances")
            if inst is not None and len(inst):
                h, w = img.shape[:2]
                inst.convert_bbox("xyxy")
                inst.denormalize(w, h)
                keep = np.ones(len(inst), bool)
                for i, b in enumerate(inst.bboxes):
                    x0, y0, x1, y1 = int(max(b[0], 0)), int(max(b[1], 0)), int(min(math.ceil(b[2]), w)), int(min(math.ceil(b[3]), h))
                    if x1 > x0 and y1 > y0 and float(a[y0:y1, x0:x1].mean()) > self.cover:
                        keep[i] = False
                if not keep.all():
                    labels["instances"] = inst[keep]
                    labels["cls"] = labels["cls"][keep]
        labels["img"] = photometric(img, self.strength)
        return labels


def install(strength=1.0):
    """Wrap YOLODataset.build_transforms once. Call before model.train()."""
    from ultralytics.data.dataset import YOLODataset

    if getattr(YOLODataset, "_strong_aug", None):
        return
    orig = YOLODataset.build_transforms

    def build_transforms(self, hyp=None):
        T = orig(self, hyp)
        if self.augment:
            T.transforms.insert(len(T.transforms) - 1, StrongAug(strength))
        return T

    YOLODataset.build_transforms = build_transforms
    YOLODataset._strong_aug = True


if __name__ == "__main__":
    import glob

    d, out = sys.argv[1], sys.argv[2]
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 12
    random.seed(0)
    np.random.seed(0)
    files = sorted(glob.glob(f"{d}/*.jpg"))
    files = [files[i] for i in np.linspace(0, len(files) - 1, n).astype(int)]
    TW, TH = 480, 480
    sheet = np.full(((n + 3) // 4 * TH, 4 * TW, 3), 255, np.uint8)
    for k, fp in enumerate(files):
        im = cv2.imread(fp)
        s = min(TW / im.shape[1], TH / im.shape[0])
        im = cv2.resize(im, (int(im.shape[1] * s), int(im.shape[0] * s)))
        if random.random() < 0.6:
            im, _ = occluders(im)
        im = photometric(im, 1.6)
        sheet[(k // 4) * TH:(k // 4) * TH + im.shape[0], (k % 4) * TW:(k % 4) * TW + im.shape[1]] = im
    cv2.imwrite(out, sheet, [cv2.IMWRITE_JPEG_QUALITY, 90])
    print("wrote", out)
