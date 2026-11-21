"""Re-fit intrinsics from saved ChArUco photos with a chosen distortion model, write Kripner-format JSON.
usage: python recalib.py "<glob>" <camera> <model string> <out.json> [full|fixK3|k1k2|k1]"""
import sys, glob, os, json
import cv2, numpy as np
sys.path.insert(0, os.path.expanduser("~/Desktop/chess/chess-bot/src/robot"))
import calib_charuco as cc

pat, camera, model, out = sys.argv[1:5]
which = sys.argv[5] if len(sys.argv) > 5 else "k1"
F = cv2.CALIB_FIX_K3
flags = {"full": 0, "fixK3": F, "k1k2": F | cv2.CALIB_ZERO_TANGENT_DIST,
         "k1": F | cv2.CALIB_FIX_K2 | cv2.CALIB_ZERO_TANGENT_DIST}[which]
board = cc.make_board(30.0)
objs, imgs = [], []
for p in sorted(glob.glob(pat)):
    img = cv2.imread(p); size = img.shape[1::-1]
    c, ids = cc.detect(img, board)
    if ids is None or len(ids) < 8: continue
    o, i = board.matchImagePoints(c, ids); objs.append(o); imgs.append(i)
rms, K, d, _, _ = cv2.calibrateCamera(objs, imgs, size, None, None, flags=flags)
res = {"rms_px": float(rms), "K": K.tolist(), "dist": d.ravel().tolist(), "image_size": list(size), "n_images": len(objs)}
j = cc.kripner_json(res, camera, model=model)
j["square_mm"] = 30.0
j["photos"] = os.path.dirname(pat)
j["dist_model"] = which
open(out, "w").write(json.dumps(j, indent=2))
print(f"{camera}: {which} rms {rms:.3f} px, {len(objs)} views, fx {K[0,0]:.1f} fy {K[1,1]:.1f} cx {K[0,2]:.1f} cy {K[1,2]:.1f} dist {np.round(d.ravel(),4).tolist()} -> {out}")
