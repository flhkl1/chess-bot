"""Compare distortion models on one camera's photos: full 5-term vs K3 fixed vs k1 only.
Leave-one-out reprojection error tells which model generalises; also prints where a pixel at the image corner/edge
lands after undistortion under each model (a sanity check on wild coefficients).
usage: python calib_variants.py "<glob>" """
import sys, glob, os
import cv2, numpy as np
sys.path.insert(0, os.path.expanduser("~/Desktop/chess/chess-bot/src/robot"))
import calib_charuco as cc

paths = sorted(glob.glob(sys.argv[1]))
board = cc.make_board(30.0)
objs, imgs = [], []
for p in paths:
    img = cv2.imread(p); size = img.shape[1::-1]
    c, ids = cc.detect(img, board)
    if ids is None or len(ids) < 8: continue
    o, i = board.matchImagePoints(c, ids); objs.append(o); imgs.append(i)
print(len(objs), "views", size)
F = cv2.CALIB_FIX_K3
models = {"full": 0, "fixK3": F, "k1k2_noTan": F | cv2.CALIB_ZERO_TANGENT_DIST,
          "k1_only": F | cv2.CALIB_FIX_K2 | cv2.CALIB_ZERO_TANGENT_DIST}
W, H = size
probe = np.array([[[0, 0]], [[W - 1, 0]], [[W / 2, 0]], [[0, H / 2]], [[W * 0.25, H * 0.25]]], np.float32)
for name, fl in models.items():
    rms, K, d, rv, tv = cv2.calibrateCamera(objs, imgs, size, None, None, flags=fl)
    loo = []
    for k in range(len(objs)):
        tr_o = objs[:k] + objs[k + 1:]; tr_i = imgs[:k] + imgs[k + 1:]
        _, K2, d2, _, _ = cv2.calibrateCamera(tr_o, tr_i, size, None, None, flags=fl)
        ok, r, t = cv2.solvePnP(objs[k], imgs[k], K2, d2)
        pr, _ = cv2.projectPoints(objs[k], r, t, K2, d2)
        loo.append(np.sqrt(((pr - imgs[k]) ** 2).sum(-1).mean()))
    und = cv2.undistortPoints(probe, K, d, P=K).reshape(-1, 2)
    shift = np.linalg.norm(und - probe.reshape(-1, 2), axis=1)
    print(f"{name:12s} rms {rms:.3f}  LOO-PnP {np.mean(loo):.3f}  fx {K[0,0]:.1f} fy {K[1,1]:.1f} cx {K[0,2]:.1f} cy {K[1,2]:.1f}"
          f"  dist {np.round(d.ravel(), 4).tolist()}  undistort shift px corner/top-mid/left-mid/quarter {np.round(shift[[0,2,3,4]],1).tolist()}")
