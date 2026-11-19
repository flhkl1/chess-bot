"""Contact sheets of kept frames from the manifest (labels drawn): python qa_out.py SOURCE N OUT_PREFIX [seed]   -> OUT_PREFIX_<k>.jpg (20 per sheet)"""
import json, random, sys
import cv2, numpy as np
sys.path[:0] = ["src/pieces/real/stress"]
import deck_lib as L
src, n, pre = sys.argv[1], int(sys.argv[2]), sys.argv[3]
rows = [json.loads(l) for l in open(f"data/harvest/out/{src}.jsonl")]
random.Random(int(sys.argv[4]) if len(sys.argv) > 4 else 0).shuffle(rows)
ims, labs = [], []
for r in rows[:n]:
    im = cv2.imread(f"data/harvest/out/{r['path']}"); y = np.array(r["labels"])
    ims.append(L.draw_preds(im, r["corners"], y, y, 520)); labs.append(f"{r['video'][:8]} t{r['t']} p{r['ply']} {r['agree']}/{r['elev']:.0f}deg")
for s in range(0, len(ims), 20):
    cv2.imwrite(f"{pre}_{s//20}.jpg", L.mosaic(ims[s:s+20], 5, 400, labs[s:s+20]), [cv2.IMWRITE_JPEG_QUALITY, 85])
print(len(ims))
