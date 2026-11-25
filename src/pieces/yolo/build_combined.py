"""Build an Ultralytics detect dataset (symlinked images + PR #19 rule boxes) from a per-square-label manifest (rows: path, store, corners a1,h1,h8,a8, labels[64], optional f).
Used for the DINO-reader-data YOLO retrain (docs/yolo_finetune_prereg.md).  Never touches yolo_work/detect.
  python build_combined.py --repo <worktree> --drive <dir with Drive images> --out <dir> --train combined_train.jsonl --val combined_val.jsonl
  python build_combined.py ... --finetune h45_fit_finetune.jsonl --finetune-images <dir>   (rows repeated as distinct symlinks)"""
import argparse
import json
import os
import shutil
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y


def resolve(r, repo, drive):
    p = r["path"]
    if os.path.isabs(p):
        return p
    return os.path.join(repo, "dataset", p) if r.get("store") == "repo" else os.path.join(drive, p[len("images/"):] if p.startswith("images/") else p)


def write_split(rows, name, out, repo, drive, stats, tag):
    os.makedirs(f"{out}/images/{name}", exist_ok=True)
    os.makedirs(f"{out}/labels/{name}", exist_ok=True)
    s = stats.setdefault(name, {"images": 0, "missing": 0, "boxes": 0, "dropped": 0, "clipped_gt10pct": 0, "per_class": [0] * 12, "per_src": {}})
    index = []
    for k, r in enumerate(rows):
        ip = resolve(r, repo, drive)
        if not os.path.exists(ip):
            s["missing"] += 1
            continue
        W, H = Image.open(ip).size
        c = np.asarray(r["corners"], float)
        y = np.asarray(r["labels"], int)
        assert (y >= 0).all(), "hidden squares not supported here"
        cam = Y.camera(c, W, H, r.get("f"))
        lines = []
        for sq, cl, b in Y.board_boxes(cam, y):
            bb, lost = Y.clip_box(b, W, H)
            if bb[2] - bb[0] < 2 or bb[3] - bb[1] < 2 or lost > 0.7:
                s["dropped"] += 1
                continue
            s["clipped_gt10pct"] += lost > 0.1
            lines.append(f"{cl - 1} {(bb[0] + bb[2]) / 2 / W:.6f} {(bb[1] + bb[3]) / 2 / H:.6f} {(bb[2] - bb[0]) / W:.6f} {(bb[3] - bb[1]) / H:.6f}")
            s["per_class"][cl - 1] += 1
        iid = f"{tag}{k:06d}"
        os.symlink(os.path.abspath(ip), f"{out}/images/{name}/{iid}.jpg")
        open(f"{out}/labels/{name}/{iid}.txt", "w").write("\n".join(lines) + ("\n" if lines else ""))
        s["images"] += 1
        s["boxes"] += len(lines)
        s["per_src"][r.get("source", "?")] = s["per_src"].get(r.get("source", "?"), 0) + 1
        index.append({"id": iid, "path": ip, "corners": c.tolist(), "y": y.tolist(), "f": r.get("f"), "src": r.get("source", "?")})
    return index


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", required=True)
    ap.add_argument("--drive", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--train")
    ap.add_argument("--val")
    ap.add_argument("--finetune")
    ap.add_argument("--finetune-val")
    a = ap.parse_args()
    assert shutil.disk_usage("/").free > 2e9, "disk free < 2 GB"
    assert not os.path.exists(a.out) or not os.listdir(a.out), "out dir must be new/empty"
    load = lambda f: [json.loads(x) for x in open(f)]  # noqa: E731
    stats, idx = {}, {}
    if a.finetune:
        ft = load(a.finetune)
        idx["train"] = write_split(ft, "train", a.out, a.repo, a.drive, stats, "ft")
        idx["val"] = write_split(load(a.finetune_val), "val", a.out, a.repo, a.drive, stats, "fv")
    else:
        idx["train"] = write_split(load(a.train), "train", a.out, a.repo, a.drive, stats, "t")
        idx["val"] = write_split(load(a.val), "val", a.out, a.repo, a.drive, stats, "v")
    for sp, st in stats.items():
        print(sp, json.dumps(st, default=int), flush=True)
    open(f"{a.out}/data.yaml", "w").write(f"path: {a.out}\ntrain: images/train\nval: images/val\nnames:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(Y.NAMES[1:])))
    json.dump(stats, open(f"{a.out}/stats.json", "w"), indent=1, default=int)
    json.dump(idx, open(f"{a.out}/index.json", "w"))
