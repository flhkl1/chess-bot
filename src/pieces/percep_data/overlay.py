"""overlay.py <pre.jsonl> <out.png> <which: l|s> idx...: draw refined grid + predicted class letters (reader l or s) on the images, one sheet."""
import sys, json, cv2, numpy as np
rows = [json.loads(l) for l in open(sys.argv[1])]; rows = [r for r in rows if r['status'] == 'board']
w = sys.argv[3]; idx = [int(i) for i in sys.argv[4:]]; L = 'PNBRQKpnbrqk'; tiles = []
for i in idx:
    r = rows[i]; im = cv2.imread(r['local']); c = np.array(r['corners'], np.float32)
    H = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), c)
    for k, p in enumerate(r['pred_' + w]):
        f, rk = k % 8, k // 8; q = H @ np.array([f + .5, rk + .5, 1.]); q = q[:2] / q[2]
        cv2.circle(im, tuple(int(x) for x in q), 3, (0, 255, 255), -1)
        if p: cv2.putText(im, L[p - 1], (int(q[0]) - 5, int(q[1]) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255) if p < 7 else (255, 0, 0), 2)
    cv2.putText(im, f"a1={tuple(int(x) for x in c[0])} agree={r['agree']}", (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 0), 2)
    cv2.circle(im, tuple(int(x) for x in c[0]), 8, (0, 255, 0), 2)
    tiles.append(cv2.resize(im, (480, 360)))
while len(tiles) % 3: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite(sys.argv[2], np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]))
