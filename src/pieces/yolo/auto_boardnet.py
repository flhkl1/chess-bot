"""Fully automatic pipeline of the ViT-S on Fenit and ChessReD test: round-2 BoardNet (multi-scale + lattice refinement, most inliers) corners, then the multiset ViT-S (upright, focal from the corners) for the 4 rotations of the board,
stored like src/pieces/rules/frame_probs.py: {id: None | {"A": (4,64,8), "rolled": corners}}. Lets YOLO-detect be scored on the SAME automatic corners and compared photo by photo.  cwd = data checkout; dibs (GPU 2G)."""
import os
import pickle
import sys

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y
from crop_models import make_net
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas
from models import BoardNet
from multiscale_detect import best
from pose import focal_elev, nadir_canvas

bn = BoardNet().cuda().eval()
bn.load_state_dict(torch.load("results/pieces/multiset/board_r2/board_last.pt"))
net = make_net("dinos-ft-upright").cuda().eval()
net.load_state_dict(torch.load("results/pieces/multiset/cls/vits_upright/squares.pt"))
for name, loader in (("fenit", Y.load_fenit), ("chessred_test", lambda: Y.load_chessred("test"))):
    out = {}
    for it in loader():
        im = cv2.imread(it["path"])
        q, info = best(bn, im)
        if q is None:
            out[it["id"]] = None
            continue
        rl = order_ccw_visual(np.asarray(q, float))
        qq, _ = canonical_quad(rl)
        h, w = im.shape[:2]
        x = ((torch.from_numpy(warp_canvas(im, qq)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
        fl = focal_elev(rl, w, h)[0]
        Kf = np.array([[fl, 0, w / 2], [0, fl, h / 2], [0, 0, 1.0]])
        with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
            o = net(x, torch.from_numpy(nadir_canvas(rl, Kf, qq))[None].cuda())
        pr = torch.softmax(o["type"].float(), -1)[0].cpu().numpy()
        lum = o["lum"].float()[0].cpu().numpy()
        arr = np.zeros((4, 64, 8), np.float16)
        for k in range(4):
            _, ik = canonical_quad(np.roll(rl, -k, axis=0))
            perm = canvas_perm(ik)
            arr[k][perm, :7] = pr
            arr[k][perm, 7] = lum
        out[it["id"]] = {"A": arr, "rolled": rl}
    pickle.dump(out, open(f"{Y.WORK}/auto_{name}.pkl", "wb"))
    print(name, len(out), "no board:", sum(v is None for v in out.values()), flush=True)
