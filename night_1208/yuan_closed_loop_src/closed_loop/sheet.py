"""Contact sheet of one sim episode: the loop condition's annotated wrist frames in order (green: board corners used, red cross: the
controller's TCP from the board, yellow ring: its piece estimate at the grasp height, white dot: the true piece axis), each with
its true TCP error and, at pick frames, the fused piece error.

  python sheet.py RUN_DIR EPISODE [OUT.jpg] [--cond loop]
"""
import argparse
import glob
import json
import os

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("episode", type=int)
    ap.add_argument("out", nargs="?")
    ap.add_argument("--cond", default="loop")
    ap.add_argument("--width", type=int, default=480)
    a = ap.parse_args()
    r = [json.loads(l) for l in open(os.path.join(a.run, "episodes.jsonl")) if l.strip()]
    r = [x for x in r if x["episode"] == a.episode and x["cond"] == a.cond][0]
    d = os.path.join(a.run, f"ep{a.episode:03d}", "img")
    w, h = a.width, a.width * 9 // 16
    tiles = []
    for x in r["log"]:
        f = sorted(glob.glob(os.path.join(d, f"{a.cond}_*_{x['tag']}_ann.jpg"))) or \
            sorted(f for f in glob.glob(os.path.join(d, f"{a.cond}_*_{x['tag']}.jpg")) if "_ann" not in f)
        if not f:
            continue
        im = cv2.resize(cv2.imread(f[0]), (w, h), interpolation=cv2.INTER_AREA)
        lines = [x["tag"]]
        if x["board"]:
            e = np.array(x["tcp_err_mm"])
            lines.append(f"TCP {np.hypot(e[0], e[1]):.1f} mm")
            if x.get("fused_err_mm"):
                lines.append(f"piece {np.hypot(*x['fused_err_mm']):.1f} mm")
        else:
            lines.append("no board")
        for i, t in enumerate(lines):
            cv2.putText(im, t, (8, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(im, t, (8, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 1, cv2.LINE_AA)
        tiles.append(im)
    cols = 4
    while len(tiles) % cols:
        tiles.append(np.full((h, w, 3), 255, np.uint8))
    sheet = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
    g, p = r["grasp"], r["place"]
    cap = (f"episode {a.episode} {a.cond}: {r['letter']} {'abcdefgh'[r['square'][0]]}{r['square'][1] + 1} -> "
           f"{'abcdefgh'[r['dest'][0]]}{r['dest'][1] + 1}   grasp u {g['u_mm']:+.1f} v {g['v_mm']:+.1f} mm"
           + (f"   place {p['dist_mm']:.1f} mm" if p else "   no place"))
    bar = np.full((40, sheet.shape[1], 3), 255, np.uint8)
    cv2.putText(bar, cap, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 0), 2, cv2.LINE_AA)
    out = a.out or os.path.join(a.run, f"sheet_ep{a.episode:03d}_{a.cond}.jpg")
    cv2.imwrite(out, np.vstack([bar, sheet]), [cv2.IMWRITE_JPEG_QUALITY, 88])
    print(out)


if __name__ == "__main__":
    main()
