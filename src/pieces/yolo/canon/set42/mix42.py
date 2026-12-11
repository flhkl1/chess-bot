"""The training list for the set42 fine-tune: everything PiecePose v1 was trained on, plus the wrist renders of the rig's set.

  python mix42.py --old ~/chess180/work/pose_v1_mix --wrist ~/chess180/work/pose_set42_v1 --out ~/chess180/work/pose_v2_set42 [--repeat 3 --val-wrist 200]

OUT/train.txt = the old train list + the wrist images --repeat times (through symlinked copies of the folder, so that every line is a
different path); OUT/val.txt = the old val list + the last --val-wrist wrist images by id, which are never in train.txt.
Ultralytics finds a label by replacing the last /images/ of the image's path with /labels/.
"""
import argparse
import glob
import os

ap = argparse.ArgumentParser()
ap.add_argument("--old", required=True)
ap.add_argument("--wrist", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--repeat", type=int, default=3)
ap.add_argument("--val-wrist", type=int, default=200)
a = ap.parse_args()
old, wrist, out = (os.path.abspath(os.path.expanduser(p)) for p in (a.old, a.wrist, a.out))
os.makedirs(out, exist_ok=True)
ims = sorted(glob.glob(wrist + "/images/s42_*.jpg"))
ims = [f for f in ims if os.path.exists(f.replace("/images/", "/labels/")[:-4] + ".txt")]
val_w, train_w = ims[-a.val_wrist:], ims[:-a.val_wrist]
lines = open(old + "/train.txt").read().split()
n_old = len(lines)
for k in range(a.repeat):
    root = wrist
    if k:
        root = "%s_r%d" % (wrist, k)
        if not os.path.exists(root):
            os.symlink(wrist, root)
    lines += [f.replace(wrist, root, 1) for f in train_w]
open(out + "/train.txt", "w").write("\n".join(lines) + "\n")
val = open(old + "/val.txt").read().split()
open(out + "/val.txt", "w").write("\n".join(val + val_w) + "\n")
head = open(old + "/data.yaml").read().split("\n", 1)[1]
open(out + "/data.yaml", "w").write("path: %s\n%s" % (out, head))
print("train", len(lines), "(old %d + wrist %d x %d) | val %d (old %d + wrist %d) | %s/data.yaml" % (n_old, len(train_w), a.repeat, len(val) + len(val_w), len(val), len(val_w), out))
