"""Contact sheet of a capture session: per board the two fixed frames and every wrist frame, titled with the coverage index, elevation and range.
python -m ik_chess.perception.capture_sheet SESSION_DIR OUT.jpg [board_id]"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np


def sheet(sdir, out, board=None, cols=5, w=384):
    sdir = Path(sdir)
    p = sorted(sdir.glob("board_*.json")) + sorted(sdir.glob("board_*.draft.json"))
    p = [x for x in p if board is None or board in x.name][0]
    d = json.loads(p.read_text())
    tiles = []
    for v in d["views"]:
        im = cv2.imread(str(sdir.parent / v["image"]))
        im = cv2.resize(im, (w, int(w * im.shape[0] / im.shape[1])))
        t = v["camera"] if v["camera"] != "wrist" else f"wrist {v['wrist']['cover_index']:02d} el {v['wrist']['elevation_deg']:.0f} r {v['wrist']['range_cm']:.0f}cm"
        cv2.rectangle(im, (0, 0), (w, 22), (0, 0, 0), -1)
        cv2.putText(im, t, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        tiles.append(im)
    h = max(t.shape[0] for t in tiles)
    rows = []
    for i in range(0, len(tiles), cols):
        r = tiles[i:i + cols]
        r = [cv2.copyMakeBorder(t, 0, h - t.shape[0], 0, 0, cv2.BORDER_CONSTANT) for t in r] + [np.zeros((h, w, 3), np.uint8)] * (cols - len(r))
        rows.append(np.hstack(r))
    cv2.imwrite(str(out), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 90])
    print(d["board_id"], d["fen"], "label_source", d["label_source"], len(d["views"]), "views")


if __name__ == "__main__":
    sheet(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
