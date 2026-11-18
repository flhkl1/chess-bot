"""Cache every annotated ChessReD2K photo resized to 1536 px (the size eval_chessred.py uses) as JPEG q95.
  python src/pieces/real/cache_images.py   # -> data/pieces/real/img1536/<id>.jpg (about 0.9 GB, gitignored; never committed)"""

import os
import sys
from multiprocessing import Pool

import cv2

sys.path[:0] = ["src/data", "src/board"]
from chessred import ChessReD

ds = ChessReD("data/chessred")
OUT = "data/pieces/real/img1536"
os.makedirs(OUT, exist_ok=True)


def one(iid):
    f = f"{OUT}/{iid}.jpg"
    if os.path.exists(f):
        return
    im = cv2.imread(ds.image_path(iid))
    s = 1536 / max(im.shape[:2])
    cv2.imwrite(f, cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 95])


if __name__ == "__main__":
    ids = sorted(ds.corners)
    with Pool(12) as p:
        p.map(one, ids, chunksize=8)
    print(len(ids), "cached")
