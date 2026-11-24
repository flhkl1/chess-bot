"""rf_classcrops.py <export dir> <out.png> [n]: one row per category id with n random box crops, to map class ids to pieces by eye."""
import json, sys, random, cv2, numpy as np
d, out = sys.argv[1], sys.argv[2]; n = int(sys.argv[3]) if len(sys.argv) > 3 else 10
j = json.load(open(f'{d}/train/_annotations.coco.json')); im = {i['id']: i for i in j['images']}
by = {}
for a in j['annotations']: by.setdefault(a['category_id'], []).append(a)
random.seed(1); rows = []
for cid in sorted(by):
    row = []
    for a in random.sample(by[cid], min(n, len(by[cid]))):
        x = cv2.imread(f"{d}/train/{im[a['image_id']]['file_name']}"); bx, by_, bw, bh = [int(t) for t in a['bbox']]
        c = x[max(by_, 0):by_ + bh, max(bx, 0):bx + bw]
        if c.size == 0: c = np.zeros((10, 10, 3), np.uint8)
        row.append(cv2.resize(c, (96, 96)))
    while len(row) < n: row.append(np.zeros((96, 96, 3), np.uint8))
    r = np.hstack(row); cv2.putText(r, f'id {cid} (n={len(by[cid])})', (3, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1); rows.append(r)
cv2.imwrite(out, np.vstack(rows))
