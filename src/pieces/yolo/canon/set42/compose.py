"""Renders of render_set42.py -> training images of the wrist view as the loop's detector sees it.

  python compose.py RENDER_DIR OUT_DIR --jaws REAL_FRAMES_DIR --samples samples.json [--seed 0]

Per image:
  - the REAL jaws are pasted on: the pixels of one real open-jaw frame inside the two jaw outlines below (traced once on the median of
    the 78 open-jaw frames of 2026-12-06; the fixed jaw is rigid with the camera and the moving jaw always opens to the same 18 degrees);
  - close range is out of focus (the wrist camera has a fixed focus), stronger the lower the camera;
  - the room's warm light, exposure, a little noise, JPEG;
  - the frame is turned by 180 degrees, as perceive.py turns it before the model (heads up, like every other training image);
  - labels in YOLO pose format as add_synth.py writes them: classes P N B R Q K p n b r q k, two keypoints (base centre on the board,
    top of the axis), "0 0 0" for a keypoint outside the frame. The box is the one around the part of the piece inside the frame
    (render_set42.cut_labels), not the whole projection cut at the frame: this close, a piece that leaves the frame next to the lens
    projects many times wider than what is seen of it. A piece is dropped when less than a quarter of it is inside the frame or more
    than 65 % of its box is under a jaw. A keypoint under a jaw keeps its true place (the loop needs the base of the piece between
    the jaws).
"""
import argparse
import glob
import json
import os
import random

import cv2
import numpy as np

NAMES = "PNBRQKpnbrqk"
FIXED = [(598, 462), (618, 466), (630, 500), (632, 560), (638, 610), (634, 660), (630, 720), (392, 720), (392, 668), (420, 645), (445, 612),
         (498, 585), (503, 540), (510, 508), (535, 490), (575, 488), (588, 475)]
MOVING = [(948, 474), (975, 480), (1000, 498), (1040, 505), (1080, 525), (1125, 560), (1170, 595), (1215, 632), (1260, 668), (1280, 688),
          (1280, 720), (985, 720), (972, 690), (955, 650), (938, 615), (932, 570), (936, 525), (940, 495)]


def jaw_alpha(W=1280, H=720):
    a = np.zeros((H, W), np.uint8)
    cv2.fillPoly(a, [np.array(FIXED, np.int32)], 255)
    cv2.fillPoly(a, [np.array(MOVING, np.int32)], 255)
    return cv2.GaussianBlur(a.astype(np.float32) / 255, (0, 0), 1.8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("out")
    ap.add_argument("--jaws", required=True, help="folder of the real look frames")
    ap.add_argument("--samples", required=True, help="their samples.json (jaw opening and look tag per frame)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--p_jaws", type=float, default=0.93)
    ap.add_argument("--min_vis", type=float, default=0.25, help="a piece with a smaller share of its mesh inside the frame gets no label")
    ap.add_argument("--keep_plain", action="store_true", help="also save the frame before the 180 degree turn, for looking at")
    a = ap.parse_args()
    os.makedirs(a.out + "/images", exist_ok=True)
    os.makedirs(a.out + "/labels", exist_ok=True)
    meta = json.load(open(a.samples))
    real = [f["file"] for f in meta["frames"] if f.get("jaw_deg", 0) > 15 and (f["tag"].startswith("hover") or f["tag"].startswith("post"))]
    alpha = jaw_alpha()
    recs = []
    for l in open(a.src + "/labels.jsonl"):
        try:
            recs.append(json.loads(l))
        except json.JSONDecodeError:                      # the line a render in progress is writing
            pass
    done, n_lab, n_drop = 0, 0, 0
    log = open(a.out + "/meta.jsonl", "a")               # several render parts go into one folder; frames composed earlier are skipped
    for rec in recs:
        if os.path.exists("%s/labels/s42_%06d.txt" % (a.out, rec["id"])):
            continue
        r = random.Random(a.seed * 1_000_003 + rec["id"])
        nr = np.random.default_rng(a.seed * 1_000_003 + rec["id"])
        im = cv2.imread("%s/img/%06d.jpg" % (a.src, rec["id"]))
        if im is None:
            continue
        H, W = im.shape[:2]
        im = im.astype(np.float32)
        # out of focus at close range
        h = rec.get("cam_mm", 100.0)
        s = r.uniform(0.0, 1.0) + max(0.0, (95.0 - h) / 95.0) * r.uniform(0.8, 3.2)
        if s > 0.3:
            im = cv2.GaussianBlur(im, (0, 0), s)
        # the room's light: warm, and the exposure
        if r.random() < 0.75:
            g = np.array([r.uniform(0.62, 1.0), r.uniform(0.85, 1.02), r.uniform(1.0, 1.18)], np.float32)       # B, G, R
            im *= g / g.mean() * r.uniform(0.9, 1.05)
        im = 255.0 * np.clip(im / 255.0, 0, 1) ** r.uniform(0.9, 1.3)
        hi = float(np.percentile(im.max(-1)[::4, ::4], 85))
        if hi > 238:                                        # the wrist camera exposes for the board: no frame of the rig is burnt out
            im *= r.uniform(190, 230) / hi
        jaws = r.random() < a.p_jaws
        cover = np.zeros((H, W), np.float32)
        if jaws:
            jf = r.choice(real)
            j = cv2.imread(os.path.join(a.jaws, jf)).astype(np.float32)
            j = np.clip(j * r.uniform(0.8, 1.2) + r.uniform(-8, 8), 0, 255)
            if r.random() < 0.5:
                j = cv2.GaussianBlur(j, (0, 0), r.uniform(0.5, 1.5))
            cover = alpha
            im = im * (1 - alpha[..., None]) + j * alpha[..., None]
        im += nr.normal(0, r.uniform(1.0, 5.0), im.shape).astype(np.float32)
        im = np.clip(im, 0, 255).astype(np.uint8)
        ok, enc = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, r.randint(62, 93)])
        im = cv2.imdecode(enc, cv2.IMREAD_COLOR)
        rows, kept = [], []
        for p in rec["pieces"]:
            if p.get("behind") or p.get("t") is None:
                continue
            if "vis_frac" in p:                               # the box around the part of the mesh inside the frame (render_set42.cut_labels)
                if p["vis_box"] is None or p["vis_frac"] < a.min_vis:
                    n_drop += 1
                    continue
                cx0, cy0, cx1, cy1 = p["vis_box"]
            else:
                x0, y0, x1, y1 = p["tight"]
                cx0, cy0, cx1, cy1 = max(0.0, x0), max(0.0, y0), min(W - 1.0, x1), min(H - 1.0, y1)
                if (cx1 - cx0) * (cy1 - cy0) < 0.3 * max(1e-6, (x1 - x0) * (y1 - y0)):
                    n_drop += 1
                    continue
            if cx1 - cx0 < 8 or cy1 - cy0 < 8:
                n_drop += 1
                continue
            sub = cover[int(cy0):int(cy1) + 1, int(cx0):int(cx1) + 1]
            if sub.size and float((sub > 0.5).mean()) > 0.65:
                n_drop += 1
                continue
            cls = NAMES.index(p["t"] if p["side"] == 0 else p["t"].lower())
            # turned by 180 degrees
            bx0, by0, bx1, by1 = max(0.0, W - 1 - cx1), max(0.0, H - 1 - cy1), W - 1 - cx0, H - 1 - cy0      # a point on the last pixel column turns to just left of 0
            row = [cls, (bx0 + bx1) / 2 / W, (by0 + by1) / 2 / H, (bx1 - bx0) / W, (by1 - by0) / H]
            for k in ("base", "top"):
                u, v = p[k]
                row += [max(0.0, W - 1 - u) / W, max(0.0, H - 1 - v) / H, 2] if 0 <= u < W and 0 <= v < H else [0.0, 0.0, 0]
            rows.append(row)
            kept.append(dict(t=p["t"], side=p["side"], fallen=bool(p.get("fallen")), off=bool(p.get("off"))))
        name = "s42_%06d" % rec["id"]
        if a.keep_plain:
            os.makedirs(a.out + "/plain", exist_ok=True)
            cv2.imwrite("%s/plain/%s.jpg" % (a.out, name), im, [cv2.IMWRITE_JPEG_QUALITY, 92])
        cv2.imwrite("%s/images/%s.jpg" % (a.out, name), cv2.rotate(im, cv2.ROTATE_180), [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open("%s/labels/%s.txt" % (a.out, name), "w") as f:
            f.write("".join("%d " % row[0] + " ".join("%d" % v if i in (7, 10) else "%.6f" % v for i, v in enumerate(row[1:], 1)) + "\n" for row in rows))
        log.write(json.dumps(dict(name=name, id=rec["id"], look=rec.get("look"), look_kind=rec.get("look_kind"), target=rec.get("target"), cam_mm=rec.get("cam_mm"),
                                  set_board=rec.get("set_board"), set_pieces=rec.get("set_pieces"), shadow=rec.get("shadow"), lamp=rec.get("lamp"), jaws=jaws,
                                  n=len(rows), pieces=kept)) + "\n")
        done += 1
        n_lab += len(rows)
    print("composed", done, "images,", n_lab, "labelled pieces,", n_drop, "dropped (outside the frame or under a jaw); real jaw frames used:", len(real),
          "of", len(glob.glob(a.jaws + "/*.jpg")))


if __name__ == "__main__":
    main()
