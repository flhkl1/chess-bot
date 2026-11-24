"""queue_sheet.py <queue.jsonl> <out prefix> [cols]: eye-check sheet(s), one tile per BOARD of a label_ui queue, with the grid drawn on the image, the board number and the group label.
Rule (2026-11-23): nothing is served to the user before a person has looked at every tile of its sheet and dropped what is not a real chess board with pieces."""
import json, sys, cv2, numpy as np
Q = [json.loads(l) for l in open(sys.argv[1])]; cols = int(sys.argv[3]) if len(sys.argv) > 3 else 4; seen = {}; tiles = []
for q in Q:
    if q['image'] in seen: continue
    seen[q['image']] = len(seen) + 1; im = cv2.imread(q['image']); c = np.array(q['corners'], np.float32)
    H = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), c)
    t = max(2, im.shape[1] // 400)
    for k in range(9):
        for a, b in (((k, 0), (k, 8)), ((0, k), (8, k))):
            p = H @ np.array([*a, 1.]); r = H @ np.array([*b, 1.]); cv2.line(im, tuple(int(x) for x in p[:2] / p[2]), tuple(int(x) for x in r[:2] / r[2]), (0, 255, 0), t)
    g = cv2.resize(im, (480, 360)); cv2.rectangle(g, (0, 0), (480, 24), (0, 0, 0), -1)
    cv2.putText(g, f"{seen[q['image']]}: {q['group'].split(': ')[-1][:52]}", (3, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1); tiles.append(g)
per = cols * 4
for s in range(0, len(tiles), per):
    t = tiles[s:s + per]
    while len(t) % cols: t.append(np.zeros_like(tiles[0]))
    cv2.imwrite(f"{sys.argv[2]}_{s // per}.png", np.vstack([np.hstack(t[i:i + cols]) for i in range(0, len(t), cols)]))
print(len(tiles), 'boards,', (len(tiles) + per - 1) // per, 'sheet(s)')
