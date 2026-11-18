"""Contact sheet of the probe: per video the frame with the best non-overlay board candidate, quad drawn. python probe_sheet.py OUT.jpg [min_good]"""
import json, sys, cv2, numpy as np
sys.path.insert(0, "src/pieces/harvest")
from probe import axis_aligned
P = "data/harvest/probe"
C = {}
for l in open("data/harvest/disc/cands2.jsonl"):
    r = json.loads(l); C[r["video"]] = r
best = {}
for l in open(f"{P}/reads.jsonl"):
    r = json.loads(l); v = r["id"].rsplit("_", 1)[0]
    for c in r["cands"]:
        if not c["overlay"] and not axis_aligned(c["quad"]) and c["inliers"] >= 25 and (v not in best or c["inliers"] > best[v][1]):
            best[v] = (r["id"], c["inliers"], c["quad"])
sc = {json.loads(l)["video"]: json.loads(l) for l in open("data/harvest/disc/probe.jsonl")}
vs = sorted(best, key=lambda v: -sc[v]["good"])[int(sys.argv[2]):int(sys.argv[3])]
ims = []
for v in vs:
    im = cv2.imread(f"{P}/all/{best[v][0]}.jpg"); q = np.array(best[v][2]).astype(int)
    cv2.polylines(im, [q.reshape(-1, 1, 2)], True, (0, 255, 0), 3)
    im = cv2.resize(im, (400, 225)); cv2.putText(im, f"{v[:11]} {C[v]['channel'][:10]}", (4, 14), 0, 0.45, (0, 255, 255), 1); ims.append(im)
while len(ims) % 4: ims.append(np.zeros_like(ims[0]))
cv2.imwrite(sys.argv[1], np.vstack([np.hstack(ims[i:i + 4]) for i in range(0, len(ims), 4)]), [cv2.IMWRITE_JPEG_QUALITY, 80])
print(len(vs))
