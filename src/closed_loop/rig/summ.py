"""One screen about a run of the loop + a contact sheet of its frames.  summ.py OUT_DIR [SHEET.jpg]"""
import glob
import json
import os
import sys

import cv2
import numpy as np

d = sys.argv[1]
f = os.path.join(d, "looks.jsonl")
recs = [json.loads(x) for x in open(f)] if os.path.exists(f) else json.load(open(os.path.join(d, "loop_log.json")))
for r in recs:
    tag = r.get("tag", "?")
    if tag.startswith("jaw"):
        print(f"{tag:>10}: commanded {r.get('deg_cmd')} deg, reads {r.get('deg_read')} deg")
        continue
    if "board" not in r:
        print(f"{tag:>10}: " + json.dumps({k: v for k, v in r.items() if k not in ('tag', 't', 'q')})[:150])
        continue
    s = f"{tag:>10}: "
    if r["board"]:
        dm = (np.array(r["T_cam_meas"])[:3, 3] - np.array(r["T_cam_pred"])[:3, 3]) * 1000
        s += f"{r['n']:2d} corners {r.get('rms_px', 0):.2f} px {r.get('mode', '')[:5]:5s} vision-pred {np.round(dm, 1).tolist()}"
    else:
        s += f"NO POSE: {str(r.get('why'))[:90]}"
    if "frames" in r:
        s += f" | frames {r['frames_ok']}/{r['frames']}" + (f" spread {r['spread_mm']} mm" if "spread_mm" in r else "")
    if "cmd_xy_mm" in r:
        s += f" | cmd {r['cmd_xy_mm']} dz {r['cmd_dz_mm']}"
    if "piece_xy_meas" in r:
        s += f" | piece {r.get('piece_cls')} at {np.round(np.array(r['piece_xy_meas']) * 1000, 1).tolist()}" + (f" OUTLIER {r['read_outlier_mm']}" if "read_outlier_mm" in r else "")
    elif any(k.startswith("piece_why") for k in r):
        s += " | piece: " + str([v for k, v in r.items() if k.startswith("piece_why")][0])[:50]
    print(s)
if len(sys.argv) > 2:
    names = sorted(glob.glob(os.path.join(d, "loop_*.jpg")))
    raw = [n for n in names if not n.endswith("_ann.jpg")]
    pick = [(n[:-4] + "_ann.jpg" if os.path.exists(n[:-4] + "_ann.jpg") else n) for n in raw]
    if len(pick) > 20:
        pick = [pick[i] for i in np.linspace(0, len(pick) - 1, 20).round().astype(int)]
    ims = []
    for n in pick:
        im = cv2.resize(cv2.imread(n), (400, 225))
        cv2.putText(im, os.path.basename(n)[5:-4][:26], (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
        ims.append(im)
    if ims:
        while len(ims) % 4:
            ims.append(np.zeros_like(ims[0]))
        cv2.imwrite(sys.argv[2], np.vstack([np.hstack(ims[i:i + 4]) for i in range(0, len(ims), 4)]), [cv2.IMWRITE_JPEG_QUALITY, 72])
        print(f"sheet: {len(pick)} of {len(raw)} frames -> {sys.argv[2]}")
