"""Mask the static on-screen 2D-board strip (shows rank-1 pieces = a mild answer leak) in the 98 Qatar 2023 harvest frames.
Overlay rectangle in the reference crop (frame 0) = (242,0,647,53); each frame's crop offset differs by the mean shift of its board corners
(static camera). Pixels are filled black (+4 px pad). A square whose polygon is >10% covered by the overlay is listed in `ignore_squares`
(index r*8+f, no loss). Writes masked JPEGs to ~/ds_stage/qatar_masked/<path> and dataset/manifests/qatar_mask.json."""
import json, os, cv2, numpy as np
H = "/home/andrew/berkeley/cs180/final_project/chess-bot-harvest2/data/harvest/merged_manifest.jsonl"
q = [json.loads(l) for l in open(H)]
q = [r for r in q if r["source"] == "qatar2023"]
c0 = np.array(q[0]["corners"]); rect0 = np.array([242, 0, 647, 53.])
out = {}; nign = 0
for r in q:
    c = np.array(r["corners"]); s = (c - c0).mean(0)
    x0, y0, x1, y1 = (rect0 + [s[0], s[1], s[0], s[1]] + [-4, -4, 4, 4])
    im = cv2.imread(r["image"]); h, w = im.shape[:2]
    X0, Y0, X1, Y1 = max(int(x0), 0), max(int(y0), 0), min(int(x1) + 1, w), min(int(y1) + 1, h)
    im[Y0:Y1, X0:X1] = 0
    dst = os.path.expanduser(f"~/ds_stage/qatar_masked/{r['path']}"); os.makedirs(os.path.dirname(dst), exist_ok=True)
    cv2.imwrite(dst, im, [cv2.IMWRITE_JPEG_QUALITY, 92])
    # squares (r*8+f), a1,h1,h8,a8 corners -> bilinear polygon per square, overlap fraction with the rectangle by raster
    Hm = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), c.astype(np.float32))
    ign = []
    for sq in range(64):
        f_, r_ = sq % 8, sq // 8
        poly = cv2.perspectiveTransform(np.array([[[f_, r_], [f_ + 1, r_], [f_ + 1, r_ + 1], [f_, r_ + 1]]], np.float32), Hm)[0]
        m = np.zeros((h, w), np.uint8); cv2.fillPoly(m, [poly.astype(np.int32)], 1)
        a = m.sum()
        if a and (m[Y0:Y1, X0:X1].sum() / a) > 0.10: ign.append(sq)
    out[r["path"]] = {"rect": [X0, Y0, X1, Y1], "ignore_squares": ign}; nign += len(ign)
json.dump(out, open("dataset/manifests/qatar_mask.json", "w"))
print(len(out), "frames masked;", nign, "ignored squares;", sum(1 for v in out.values() if v["ignore_squares"]), "frames with any")
