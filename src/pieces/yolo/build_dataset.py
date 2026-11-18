"""Build the two Ultralytics datasets (symlinked images + generated labels) under WORK:  pose (class board, 4 keypoints a1,h1,h8,a8) and detect (12 piece classes, cylinder-rule boxes).
train = video train (items_cls_train_sam: Yunker + ChessFlow + samryan18) + ChessReD train;  val = video val + ChessReD val.   cwd = data checkout.   python build_dataset.py"""
import json
import os
import shutil
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y

st = shutil.disk_usage("/")
assert st.free > 2e9, "disk free < 2 GB: stop"


def build():
    splits = {"train": Y.load_video_items("items_cls_train_sam") + Y.load_chessred("train"), "val": Y.load_video_items("items_cls_val") + Y.load_chessred("val")}
    shutil.rmtree(f"{Y.WORK}/pose", ignore_errors=True)
    shutil.rmtree(f"{Y.WORK}/detect", ignore_errors=True)
    stats = {}
    for sp, items in splits.items():
        for kind in ("pose", "detect"):
            os.makedirs(f"{Y.WORK}/{kind}/images/{sp}", exist_ok=True)
            os.makedirs(f"{Y.WORK}/{kind}/labels/{sp}", exist_ok=True)
        s = {"images": 0, "boxes": 0, "boxes_dropped": 0, "boxes_clipped_gt10pct": 0, "kp_offframe": 0, "per_class": [0] * 12, "per_src": {}}
        for it in items:
            W, H = Image.open(it["path"]).size
            it["W"], it["H"] = W, H
            ap = os.path.abspath(it["path"])
            for kind in ("pose", "detect"):
                os.symlink(ap, f"{Y.WORK}/{kind}/images/{sp}/{it['id']}.jpg")
            c = it["corners"]
            # pose
            x0, y0, x1, y1 = np.clip([c[:, 0].min(), c[:, 1].min(), c[:, 0].max(), c[:, 1].max()], 0, [W, H, W, H])
            kp = []
            for p in c:
                inside = 0 <= p[0] <= W and 0 <= p[1] <= H
                s["kp_offframe"] += not inside
                kp += [p[0] / W, p[1] / H, 2] if inside else [0, 0, 0]
            box = [(x0 + x1) / 2 / W, (y0 + y1) / 2 / H, (x1 - x0) / W, (y1 - y0) / H]
            kps = " ".join(f"{kp[i]:.6f} {kp[i + 1]:.6f} {int(kp[i + 2])}" for i in range(0, 12, 3))
            open(f"{Y.WORK}/pose/labels/{sp}/{it['id']}.txt", "w").write("0 " + " ".join(f"{v:.6f}" for v in box) + " " + kps + "\n")
            # detect
            cam = Y.camera(c, W, H, it.get("f"))
            lines = []
            for sq, cl, b in Y.board_boxes(cam, it["y"]):
                bb, lost = Y.clip_box(b, W, H)
                if bb[2] - bb[0] < 2 or bb[3] - bb[1] < 2 or lost > 0.7:
                    s["boxes_dropped"] += 1
                    continue
                s["boxes_clipped_gt10pct"] += lost > 0.1
                lines.append(f"{cl - 1} {(bb[0] + bb[2]) / 2 / W:.6f} {(bb[1] + bb[3]) / 2 / H:.6f} {(bb[2] - bb[0]) / W:.6f} {(bb[3] - bb[1]) / H:.6f}")
                s["per_class"][cl - 1] += 1
            s["boxes"] += len(lines)
            s["images"] += 1
            s["per_src"][it["src"]] = s["per_src"].get(it["src"], 0) + 1
            open(f"{Y.WORK}/detect/labels/{sp}/{it['id']}.txt", "w").write("\n".join(lines) + ("\n" if lines else ""))
        stats[sp] = s
        print(sp, json.dumps(s, default=int), flush=True)
    names_pose = "names:\n  0: board\nkpt_shape: [4, 3]\nflip_idx: [0, 1, 2, 3]\n"
    open(f"{Y.WORK}/pose.yaml", "w").write(f"path: {Y.WORK}/pose\ntrain: images/train\nval: images/val\n{names_pose}")
    open(f"{Y.WORK}/detect.yaml", "w").write(f"path: {Y.WORK}/detect\ntrain: images/train\nval: images/val\nnames:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(Y.NAMES[1:])))
    os.makedirs(Y.OUT, exist_ok=True)
    json.dump(stats, open(f"{Y.OUT}/dataset_stats.json", "w"), indent=1, default=int)


if __name__ == "__main__":
    build()
