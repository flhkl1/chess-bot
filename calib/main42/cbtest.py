import sys, cv2, numpy as np
img = cv2.imread(sys.argv[1]); g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
F = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE
for size in [(7, 7), (7, 3), (3, 7), (7, 6), (6, 7), (6, 6), (5, 5)]:
    ok, c = cv2.findChessboardCornersSB(g, size, F)
    print(size, "found" if ok else "-", (np.round(c.reshape(-1, 2)[[0, -1]], 0).tolist() if ok else ""))
ok, c = cv2.findChessboardCornersSB(g, (7, 7), F | cv2.CALIB_CB_LARGER)
print("LARGER (7,7)", ok, (c.shape if ok else ""))
