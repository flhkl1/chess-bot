"""Run a train13 checkpoint (squares13.pt) on an items list with GT corners and BoardNet corners; dump logits (N,64,13) in chess
square order + meta (same meta as baseline_dump). Then `far_rank_confusion13.py` / baseline_report-style summaries.
  python eval13.py --arch dinov2_b --ckpt squares13.pt --board board.pt --items items_all.json --out out/name13"""
import argparse, json, os, sys
import cv2, numpy as np, torch
sys.path.insert(0, os.path.dirname(__file__))
import baseline_dump as bd
from train13 import Net13
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet
from pose import focal_elev

ap = argparse.ArgumentParser()
for a in ("arch", "ckpt", "items", "out"):
    ap.add_argument("--" + a, required=True)
ap.add_argument("--board", default=None)
a = ap.parse_args()
items = json.load(open(a.items))
net = Net13(a.arch, pretrained=False).cuda().eval()
net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(a.ckpt, map_location="cpu").items()})
bn = None
if a.board:
    bn = BoardNet().cuda().eval()
    sd = torch.load(a.board, map_location="cpu")
    bn.load_state_dict(sd.get("model", sd) if isinstance(sd, dict) else sd)
G, D, meta = [], [], []
for n, it in enumerate(items):
    im = cv2.imread(it["path"]); h, w = im.shape[:2]
    c = np.asarray(it["corners"], float)
    f = it.get("f") or focal_elev(c, w, h)[0]
    K = np.array(it["K"]) if it.get("K") else np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    o, cv = bd.read(net, im, c, K)
    G.append(o["logits"])
    m = {"id": it["id"], "src": it.get("src", ""), "video": it.get("video", ""), "y": it["y"], "det_ok": False, **bd.light_stats(cv)}
    d = np.full((64, 13), np.nan)
    if bn is not None:
        s = min(bd.MAXSIDE / max(h, w), 1.0)
        sm = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA) if s < 1 else im
        lb, A = letterbox(sm)
        fb = fit_board(board_probs(bn, to_input(lb)[None])[0], A)
        if fb["ok"]:
            err, rr, k = bd.rot_to_gt(fb["corners"] / s, c)
            d = bd.read(net, im, rr, K)[0]["logits"]
            m.update(det_ok=True, det_err_sq=float(err / max(np.linalg.norm(c[1] - c[0]) / 8, 1)))
    D.append(d); meta.append(m)
np.savez_compressed(a.out + ".npz", logits=np.stack(G), det_logits=np.stack(D))
json.dump(meta, open(a.out + ".meta.json", "w"))
