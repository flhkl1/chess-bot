"""Out-of-distribution check (percep-data novelty bucket, unlabelled): BoardNet finds the board, the 13-class reader (squares13.pt, optional
calibration json) reads it in all 4 corner rotations; report board_conf, #squares with top p>0.9, #predicted pieces, plus an overlay image per board.
A confident misread on a figurative set would be a calibration bug. No GT: confident = board_conf >= 0.9 and we look at the overlay.
  python novelty_eval.py --arch dinov2_b --ckpt squares13.pt --board board.pt --dir novelty/ --calib calib.json --out outdir
--dir holds the images and a rows.json [{file, title}]."""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
import baseline_dump as bd
import calibrate as C
import orientation as OR
from orient_dump import square_gray
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet
from pose import focal_elev
from train13 import Net13

ap = argparse.ArgumentParser()
for a in ("arch", "ckpt", "board", "dir", "out"):
    ap.add_argument("--" + a, required=True)
ap.add_argument("--calib", default=None)
ap.add_argument("--use_layout", action="store_true", help="opt-in: rank-layout cue for the 0/180 tie (a positional prior); default geometry only")
ap.add_argument("--orient", default=None, help="fit_orientation json: adds the orientation term (oriented conf per rotation)")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
T, b = 1.0, np.zeros(13)
if a.calib:
    c = json.load(open(a.calib))["T_plus_class_bias"]
    T, b = c["T"], np.array(c["bias"])
net = Net13(a.arch, pretrained=False).cuda().eval()
net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(a.ckpt, map_location="cpu").items()})
bn = BoardNet().cuda().eval()
sd = torch.load(a.board, map_location="cpu")
bn.load_state_dict(sd.get("model", sd) if isinstance(sd, dict) else sd)
L = " PNBRQKpnbrqk"
res = []
for r in json.load(open(os.path.join(a.dir, "rows.json"))):
    im = cv2.imread(os.path.join(a.dir, r["file"]))
    h, w = im.shape[:2]
    s = min(bd.MAXSIDE / max(h, w), 1.0)
    sm = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA) if s < 1 else im
    lb, A = letterbox(sm)
    fb = fit_board(board_probs(bn, to_input(lb)[None])[0], A)
    out = {"file": r["file"], "title": r["title"], "board_found": bool(fb["ok"])}
    if fb["ok"]:
        cyc = fb["corners"] / s
        f = focal_elev(cyc, w, h)[0]
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        reads = []
        for k in range(4):
            c4 = np.roll(cyc, -k, 0)
            try:
                o, _ = bd.read(net, im, c4, K)
            except Exception as e:  # degenerate geometry
                reads.append({"rot": k, "error": str(e)[:80]})
                continue
            P = C.apply(o["logits"][None], T, b)[0]
            top, pr = P.max(-1), P.argmax(-1)
            reads.append({"rot": k, "board_conf": float(np.exp(np.log(np.clip(top, 1e-12, 1)).sum())), "n_top>0.9": int((top > 0.9).sum()),
                          "n_pred_pieces": int((pr > 0).sum()), "min_top": float(top.min()), "mean_top": float(top.mean()),
                          "fen_like": "".join(L[x] if x else "." for x in pr), "pred": pr.tolist(), "gray": square_gray(im, c4).tolist()})
        out["reads"] = reads
        if a.orient and all("pred" in x for x in reads):
            fit_json = json.load(open(a.orient))
            ow = np.array(fit_json["weights_parity_layout"]) if a.use_layout else fit_json["weight_parity_geometry_only"]
            F = OR.features(np.array([x["gray"] for x in reads]), np.array([x["pred"] for x in reads]))
            p = OR.orientation_probs(F, ow, use_layout=a.use_layout)
            oc, best = OR.oriented_conf([x["board_conf"] for x in reads], [x["pred"] for x in reads], p)
            out["orientation_probs"], out["oriented_conf"], out["best_rotation"] = p.tolist(), oc.tolist(), best
        out["max_board_conf"] = max((x.get("board_conf", 0) for x in reads), default=0)
        vis = im.copy()
        cv2.polylines(vis, [cyc.astype(np.int32)], True, (0, 255, 0), max(2, w // 400))
        sc = 900 / max(h, w)
        cv2.imwrite(os.path.join(a.out, r["file"].replace(".jpg", "_found.jpg")), cv2.resize(vis, None, fx=sc, fy=sc))
    res.append(out)
    print(json.dumps({k: v for k, v in out.items() if k != "reads"}), [round(x.get("board_conf", -1), 3) for x in out.get("reads", [])], flush=True)
json.dump(res, open(os.path.join(a.out, "novelty.json"), "w"), indent=1)
