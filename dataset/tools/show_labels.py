"""Draw the labels of a manifest on its images: 8x8 grid from the corners, piece letters on each square
(white pieces = white letters, black pieces = black letters), a red dot at a1.

  python dataset/tools/show_labels.py dataset/manifests/fenit.jsonl --n 6 --out /tmp/overlays   # save JPEGs
  python dataset/tools/show_labels.py dataset/manifests/fenit.jsonl --n 6 --show                 # open with feh
  python dataset/tools/show_labels.py dataset/manifests/kripner.jsonl --split test --id ep003   # filter by substring of path

Needs opencv-python and numpy. Rows without corners or labels are skipped."""
import argparse
import json
import os
import random
import subprocess

import cv2
import numpy as np

LET = " PNBRQKpnbrqk"


def fen(y):
    rows = []
    for r in range(7, -1, -1):
        s, e = "", 0
        for f in range(8):
            c = int(y[r * 8 + f])
            if c == 0:
                e += 1
                continue
            if e:
                s += str(e)
                e = 0
            s += LET[c]
        rows.append(s + (str(e) if e else ""))
    return "/".join(rows)


def render(path, corners, y, header, width=1500):
    im = cv2.imread(path)
    s = width / max(im.shape[:2])
    im = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    c = np.asarray(corners, np.float32) * s
    H = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), c)

    def pr(x, yy):
        return tuple(int(v) for v in cv2.perspectiveTransform(np.array([[[x, yy]]], np.float32), H)[0, 0])

    for t in range(9):
        cv2.line(im, pr(t, 0), pr(t, 8), (255, 255, 0), 2, cv2.LINE_AA)
        cv2.line(im, pr(0, t), pr(8, t), (255, 255, 0), 2, cv2.LINE_AA)
    sq_px = np.linalg.norm(np.subtract(pr(0, 0), pr(8, 0))) / 8
    fs = max(0.55, min(1.3, sq_px / 45))
    for sq in range(64):
        k = int(y[sq])
        if not k:
            continue
        cx, cy = pr(sq % 8 + 0.5, sq // 8 + 0.5)
        txt = LET[k]
        (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, fs, 3)
        org = (cx - tw // 2, cy + th // 2)
        fg, bg = ((255, 255, 255), (0, 0, 0)) if k <= 6 else ((0, 0, 0), (255, 255, 255))
        cv2.putText(im, txt, org, cv2.FONT_HERSHEY_SIMPLEX, fs, bg, 7, cv2.LINE_AA)
        cv2.putText(im, txt, org, cv2.FONT_HERSHEY_SIMPLEX, fs, fg, 3, cv2.LINE_AA)
    a1 = pr(0, 0)
    cv2.circle(im, a1, 9, (0, 0, 255), -1, cv2.LINE_AA)
    cv2.putText(im, "a1", (a1[0] + 10, a1[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 6, cv2.LINE_AA)
    cv2.putText(im, "a1", (a1[0] + 10, a1[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (60, 60, 255), 2, cv2.LINE_AA)
    bar = np.zeros((54, im.shape[1], 3), np.uint8)
    cv2.putText(bar, header, (12, 37), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    return np.vstack([bar, im])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    ap.add_argument("--n", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--split", help="only this split")
    ap.add_argument("--id", help="only rows whose path contains this substring")
    ap.add_argument("--out", help="directory to save overlays into")
    ap.add_argument("--show", action="store_true", help="open the overlays with feh")
    a = ap.parse_args()
    root = os.path.dirname(os.path.dirname(os.path.abspath(a.manifest)))  # dataset/
    rows = [json.loads(line) for line in open(a.manifest)]
    rows = [r for r in rows if r["corners"] and r["labels"] and (not a.split or r["split"] == a.split) and (not a.id or a.id in r["path"])]
    random.Random(a.seed).shuffle(rows)
    out = a.out or ("/tmp/show_labels" if a.show else ".")
    os.makedirs(out, exist_ok=True)
    files = []
    for k, r in enumerate(rows[: a.n]):
        assert fen(r["labels"]) == r["fen"]
        im = render(os.path.join(root, r["path"]), r["corners"], r["labels"], f"{r['source']} {r['split']} {r['group']} | {r['fen']}")
        f = os.path.join(out, f"{k:02d}_{os.path.basename(r['path'])}")
        cv2.imwrite(f, im, [cv2.IMWRITE_JPEG_QUALITY, 88])
        files.append(f)
    print("\n".join(files))
    if a.show:
        subprocess.run(["feh", "--scale-down", *files])


if __name__ == "__main__":
    main()
