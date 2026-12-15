"""Build the canonical-crop PiecePose dataset (Ultralytics pose format) from dataset/manifests/combined_{train,val}.jsonl, rows stored in the repo
(the 13,551 boards the released yolo11s-pieces-v1 was trained on, and 445 val boards).

Each image is cropped to canon.canon_box and saved (longer side <= --max-side). One label row per piece:
  class cx cy w h  base_x base_y v  top_x top_y v     (normalised to the crop; box = PR #19's rule cylinder; v = 2 inside the crop, else 0)
With --relit P a share P of the train images also gets a dim, colour-cast copy (canon.relight).
With --det the labels are detect rows (no keypoints), for a detector trained on the same pixels.

  python build_pose_ds.py --out ~/chess180/work/pose_canon [--repo REPO] [--images DIR holding dataset/images] [--relit 0.25] [--limit N] [--workers 8]
"""
import argparse
import json
import os
import sys
from multiprocessing import Pool

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canon as C  # noqa: E402

Y = C.Y
A = None


def _init(a):
    global A
    A = a


def work(job):
    k, r, split = job
    ip = os.path.join(A.images, r["path"][len("images/"):] if r["path"].startswith("images/") else r["path"])
    im = cv2.imread(ip)
    if im is None:
        return {"missing": 1}
    H, W = im.shape[:2]
    c = np.asarray(r["corners"], float)
    y = np.asarray(r["labels"], int)
    cam = Y.camera(c, W, H, r.get("f"))
    x0, y0, x1, y1 = C.canon_box(cam, W, H)
    crop = im[y0:y1, x0:x1]
    ch, cw = crop.shape[:2]
    s = min(1.0, A.max_side / max(ch, cw))
    if s < 1:
        crop = cv2.resize(crop, (max(1, round(cw * s)), max(1, round(ch * s))), interpolation=cv2.INTER_AREA)
    st = {"images": 1, "boxes": 0, "dropped": 0, "kp_out": 0, "per_class": [0] * 12, "src": r.get("source", "?"), "crop_frac": (cw * ch) / (W * H)}
    lines = []
    for sq, cl, b in Y.board_boxes(cam, y):
        bb = np.array([b[0] - x0, b[1] - y0, b[2] - x0, b[3] - y0])
        cb, lost = Y.clip_box(bb, cw, ch)
        if cb[2] - cb[0] < 2 or cb[3] - cb[1] < 2 or lost > 0.7:
            st["dropped"] += 1
            continue
        row = f"{cl - 1} {(cb[0] + cb[2]) / 2 / cw:.6f} {(cb[1] + cb[3]) / 2 / ch:.6f} {(cb[2] - cb[0]) / cw:.6f} {(cb[3] - cb[1]) / ch:.6f}"
        if not A.det:
            kp, _ = C.piece_kpts(cam, sq % 8, sq // 8, (cl - 1) % 6 + 1)
            for p in kp:
                u, v = p[0] - x0, p[1] - y0
                if 0 <= u < cw and 0 <= v < ch:
                    row += f" {u / cw:.6f} {v / ch:.6f} 2"
                else:
                    row += " 0 0 0"
                    st["kp_out"] += 1
        lines.append(row)
        st["boxes"] += 1
        st["per_class"][cl - 1] += 1
    iid = f"{split[0]}{k:06d}"
    cv2.imwrite(f"{A.out}/images/{split}/{iid}.jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, 92])
    txt = "\n".join(lines) + ("\n" if lines else "")
    open(f"{A.out}/labels/{split}/{iid}.txt", "w").write(txt)
    st["relit"] = 0
    if split == "train" and A.relit > 0:
        rng = np.random.default_rng(1000 + k)
        if rng.random() < A.relit:
            cv2.imwrite(f"{A.out}/images/{split}/{iid}_rl.jpg", C.relight(crop, rng), [cv2.IMWRITE_JPEG_QUALITY, 92])
            open(f"{A.out}/labels/{split}/{iid}_rl.txt", "w").write(txt)
            st["relit"] = 1
    st["index"] = {"id": iid, "path": r["path"], "crop": [x0, y0, x1, y1], "scale": s, "src": r.get("source", "?")}
    return st


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=C.REPO)
    ap.add_argument("--images", default=None, help="directory that holds the image folders (default <repo>/dataset/images)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-side", type=int, default=1024)
    ap.add_argument("--relit", type=float, default=0.25)
    ap.add_argument("--det", action="store_true")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--workers", type=int, default=8)
    A = ap.parse_args()
    A.images = A.images or os.path.join(A.repo, "dataset", "images")
    A.out = os.path.abspath(os.path.expanduser(A.out))
    assert not os.path.exists(A.out) or not os.listdir(A.out), "out dir must be new/empty"
    stats, index = {}, {}
    for split, man in (("train", "combined_train"), ("val", "combined_val")):
        rows = [r for r in C.load_manifest(man, A.repo) if r.get("store", "repo") == "repo" and r.get("corners") is not None and r.get("labels") is not None and min(r["labels"]) >= 0]
        if A.limit:
            rng = np.random.default_rng(0)
            rows = [rows[i] for i in sorted(rng.choice(len(rows), min(A.limit, len(rows)), replace=False))]
        os.makedirs(f"{A.out}/images/{split}", exist_ok=True)
        os.makedirs(f"{A.out}/labels/{split}", exist_ok=True)
        with Pool(A.workers, initializer=_init, initargs=(A,)) as pool:
            res = pool.map(work, [(k, r, split) for k, r in enumerate(rows)], chunksize=32)
        s = {"rows": len(rows), "images": 0, "missing": 0, "boxes": 0, "dropped": 0, "kp_out": 0, "relit": 0, "per_class": [0] * 12, "per_src": {}, "crop_frac_by_src": {}}
        idx = []
        for st in res:
            if st.get("missing"):
                s["missing"] += 1
                continue
            for key in ("images", "boxes", "dropped", "kp_out", "relit"):
                s[key] += st[key]
            s["per_class"] = [a + b for a, b in zip(s["per_class"], st["per_class"])]
            s["per_src"][st["src"]] = s["per_src"].get(st["src"], 0) + 1
            s["crop_frac_by_src"].setdefault(st["src"], []).append(st["crop_frac"])
            idx.append(st["index"])
        s["crop_frac_by_src"] = {k: round(float(np.median(v)), 3) for k, v in s["crop_frac_by_src"].items()}
        stats[split], index[split] = s, idx
        print(split, json.dumps(s), flush=True)
    names = "".join(f"  {i}: {n}\n" for i, n in enumerate(Y.NAMES[1:]))
    kp = "" if A.det else "kpt_shape: [2, 3]\nflip_idx: [0, 1]\n"
    open(f"{A.out}/data.yaml", "w").write(f"path: {A.out}\ntrain: images/train\nval: images/val\n{kp}names:\n{names}")
    json.dump(stats, open(f"{A.out}/stats.json", "w"), indent=1)
    json.dump(index, open(f"{A.out}/index.json", "w"))
