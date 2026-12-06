"""A training set for PiecePose v1 as a list of images from several dataset folders (each with images/train and labels/train side by side).

  python make_mix.py --out ~/chess180/work/pose_v1_sim --val ~/chess180/work/pose_canon --train ~/chess180/work/pose_synth_v1 [--train ~/chess180/work/pose_real_v1 ...]

Writes OUT/train.txt (one image path per line; Ultralytics finds each label by replacing /images/ with /labels/), OUT/val.txt and OUT/data.yaml.
Relit copies (*_rl.jpg, made for v0) are left out: the v1 recipe changes the light at training time.
"""
import argparse
import glob
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import canon as C  # noqa: E402

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--val", required=True)
    ap.add_argument("--train", action="append", required=True)
    a = ap.parse_args()
    out = os.path.abspath(os.path.expanduser(a.out))
    os.makedirs(out, exist_ok=True)
    lines, counts = [], {}
    for d in a.train:
        d = os.path.abspath(os.path.expanduser(d))
        fs = [f for f in sorted(glob.glob(f"{d}/images/train/*.jpg")) if not f.endswith("_rl.jpg") and os.path.exists(f.replace("/images/", "/labels/")[:-4] + ".txt")]
        counts[d] = len(fs)
        lines += fs
    open(f"{out}/train.txt", "w").write("\n".join(lines) + "\n")
    v = sorted(glob.glob(f"{os.path.abspath(os.path.expanduser(a.val))}/images/val/*.jpg"))
    open(f"{out}/val.txt", "w").write("\n".join(v) + "\n")
    names = "".join(f"  {i}: {n}\n" for i, n in enumerate(C.Y.NAMES[1:]))
    open(f"{out}/data.yaml", "w").write(f"path: {out}\ntrain: train.txt\nval: val.txt\nkpt_shape: [2, 3]\nflip_idx: [0, 1]\nnames:\n{names}")
    print("train", len(lines), counts, "| val", len(v), "|", f"{out}/data.yaml")
