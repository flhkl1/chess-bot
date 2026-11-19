"""pose2 dataset = pose train with ChessReD x3 and samryan18 x2 (extra symlinks + label copies), same val. The first pose model generalised badly out of the video-crop domain (see RESULTS.md).  python build_pose2.py"""
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y

assert shutil.disk_usage("/").free > 2e9
src, dst = f"{Y.WORK}/pose", f"{Y.WORK}/pose2"
shutil.rmtree(dst, ignore_errors=True)
for sp in ("train", "val"):
    os.makedirs(f"{dst}/images/{sp}")
    os.makedirs(f"{dst}/labels/{sp}")
n = 0
for sp in ("train", "val"):
    for f in os.listdir(f"{src}/images/{sp}"):
        stem = f[:-4]
        reps = (3 if stem.startswith("chessred_") else 2 if stem.startswith("samryan_") else 1) if sp == "train" else 1
        for k in range(reps):
            nm = stem if k == 0 else f"{stem}_d{k}"
            os.symlink(os.path.realpath(f"{src}/images/{sp}/{f}"), f"{dst}/images/{sp}/{nm}.jpg")
            shutil.copy(f"{src}/labels/{sp}/{stem}.txt", f"{dst}/labels/{sp}/{nm}.txt")
            n += 1
open(f"{Y.WORK}/pose2.yaml", "w").write(f"path: {dst}\ntrain: images/train\nval: images/val\nnames:\n  0: board\nkpt_shape: [4, 3]\nflip_idx: [0, 1, 2, 3]\n")
print("images", n)
