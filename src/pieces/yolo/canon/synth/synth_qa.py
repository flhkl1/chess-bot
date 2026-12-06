"""Contact sheet of synthetic renders with their exact labels drawn, to check them by eye.

  python synth_qa.py SYNTH_DIR OUT.jpg [N=12] [COLS=3] [FIRST=0]

Drawn per piece: tight box (green = upright, red = fallen), the axis from the base centre (dot) to the top, the class letter
(upper case = the lighter side). Yellow outline = the board corners a1, h1, h8, a8 from the camera; a1 has the dot.
"""
import json
import sys

import cv2
import numpy as np

if __name__ == "__main__":
    d, out = sys.argv[1], sys.argv[2]
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 12
    cols = int(sys.argv[4]) if len(sys.argv) > 4 else 3
    first = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    recs = [json.loads(x) for x in open(f"{d}/labels.jsonl")][first:first + n]
    TW, TH = 640, 480
    sheet = np.full(((len(recs) + cols - 1) // cols * TH, cols * TW, 3), 255, np.uint8)
    for k, r in enumerate(recs):
        im = cv2.imread(f"{d}/img/{r['id']:06d}.jpg")
        K, R, t = np.array(r["K"]), np.array(r["R"]), np.array(r["t"])
        c = np.array([[-4, -4, 0], [4, -4, 0], [4, 4, 0], [-4, 4, 0]], float) @ R.T + t
        c = (c @ K.T)[:, :2] / (c @ K.T)[:, 2:3]
        cv2.polylines(im, [c.astype(np.int32)], True, (0, 220, 255), 1, cv2.LINE_AA)
        cv2.circle(im, tuple(int(v) for v in c[0]), 5, (0, 220, 255), -1)
        for p in r["pieces"]:
            col = (0, 0, 230) if p["fallen"] else (0, 170, 0)
            x0, y0, x1, y1 = (int(round(v)) for v in p["tight"])
            cv2.rectangle(im, (x0, y0), (x1, y1), col, 1)
            b, tp = tuple(int(round(v)) for v in p["base"]), tuple(int(round(v)) for v in p["top"])
            cv2.line(im, b, tp, (255, 120, 0), 1, cv2.LINE_AA)
            cv2.circle(im, b, 3, (255, 120, 0), -1)
            cv2.putText(im, p["t"] if p["side"] == 0 else p["t"].lower(), (x0, max(10, y0 - 2)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)
        s = min(TW / im.shape[1], TH / im.shape[0])
        im = cv2.resize(im, (int(im.shape[1] * s), int(im.shape[0] * s)), interpolation=cv2.INTER_AREA)
        y, x = (k // cols) * TH, (k % cols) * TW
        sheet[y:y + im.shape[0], x:x + im.shape[1]] = im
    cv2.imwrite(out, sheet, [cv2.IMWRITE_JPEG_QUALITY, 90])
    print("fallen per image:", [r.get("n_fallen") for r in recs], "| wrote", out, sheet.shape)
