"""Large side views of chosen sets from one library, one row per set (pieces in the order K Q R B N P), to settle doubtful types.

  python -I set_closeup.py OUT.jpg LIB_DIR SET_PREFIX [SET_PREFIX ...]
"""
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib_sheet import read_obj, thumb  # noqa: E402

W, H, CAP, COLS = 170, 250, 20, 9

if __name__ == "__main__":
    out, lib, prefixes = sys.argv[1], sys.argv[2], sys.argv[3:]
    I = json.load(open(lib + "/index.json"))
    sheet = np.full((len(prefixes) * (H + CAP), COLS * W, 3), 255, np.uint8)
    for r, p in enumerate(prefixes):
        E = sorted([e for e in I if e["set"].startswith(p)], key=lambda e: ("KQRBNP".index(e["type"]), e["id"]))[:COLS]
        for c, e in enumerate(E):
            v, f = read_obj(os.path.join(lib, e["file"]))
            y0, x0 = r * (H + CAP), c * W
            sheet[y0 + CAP:y0 + CAP + H, x0:x0 + W] = cv2.cvtColor(thumb(v, f, W, H, 90000), cv2.COLOR_GRAY2BGR)
            cv2.putText(sheet, "%s%s h%.2f %s" % (e["type"], e["tier"], e["rel_h"], e["id"][-6:]), (x0 + 3, y0 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 200), 1, cv2.LINE_AA)
        print(r, p, str(E[0]["author"])[:20] if E else "none", [e["id"] for e in E])
    cv2.imwrite(out, sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])
