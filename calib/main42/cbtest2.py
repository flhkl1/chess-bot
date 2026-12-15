import sys, cv2, numpy as np
img = cv2.imread(sys.argv[1]); g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
b, gg, r = cv2.split(img.astype(np.float32))
chans = {"gray": g, "clahe": cv2.createCLAHE(3.0, (8, 8)).apply(g), "blue": img[:, :, 0],
         "r-b": cv2.normalize(r - b, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)}
for name, im in chans.items():
    for size in [(7, 7), (7, 3), (5, 5)]:
        ok, c = cv2.findChessboardCornersSB(im, size, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        ok2, c2 = cv2.findChessboardCorners(im, size, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FILTER_QUADS)
        if ok or ok2: print(name, size, "SB" if ok else "", "classic" if ok2 else "")
print("done")
