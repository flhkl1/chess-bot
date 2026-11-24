"""montage.py <out.png> <cols> <tile_w> img1 img2 ...  -- captioned contact sheet (caption = parent/filename)."""
import sys, cv2, numpy as np, os
out, cols, tw = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]); ps = sys.argv[4:]
th = int(tw * 0.75); tiles = []
for p in ps:
    im = cv2.imread(p)
    if im is None: im = np.zeros((th, tw, 3), np.uint8)
    h, w = im.shape[:2]; s = min(tw / w, th / h); im = cv2.resize(im, (int(w * s), int(h * s)))
    t = np.zeros((th + 18, tw, 3), np.uint8); t[18:18 + im.shape[0], :im.shape[1]] = im
    cv2.putText(t, (os.path.basename(os.path.dirname(p))[-22:] + '/' + os.path.basename(p))[:44], (2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 255), 1)
    tiles.append(t)
while len(tiles) % cols: tiles.append(np.zeros_like(tiles[0]))
rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
cv2.imwrite(out, np.vstack(rows))
