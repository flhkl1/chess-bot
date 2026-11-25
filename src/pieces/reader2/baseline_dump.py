"""Baseline dump: run the shipped board finder (BoardNet) + a DINOv2 square reader on item lists and save RAW per-square
outputs (type logits, occ logit, side embedding, lum) for GT corners and for detected corners, plus lighting statistics.
Analysis (decode, ECE, strata, risk curves) is in baseline_report.py.
  python baseline_dump.py --ckpt L/squares.pt --arch bb:dinov2_l --board board.pt --items items.json --out out/name"""
import argparse, json, os, sys
import cv2, numpy as np, torch

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.join(HERE, "..")
sys.path[:0] = [os.path.join(P, "real", "stress"), P, os.path.join(P, "..", ".."), os.path.join(P, "..", "board"), os.path.join(P, "backbones")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, warp_canvas
from infer import board_probs, fit_board, letterbox, to_input
from models import BoardNet
from pose import focal_elev, nadir_canvas

MAXSIDE = 1536


def light_stats(canvas_bgr):
    g = cv2.cvtColor(canvas_bgr, cv2.COLOR_BGR2GRAY).astype(float)
    b, gg, r = (canvas_bgr[..., i].astype(float).mean() for i in range(3))
    return {"med": float(np.median(g)), "p5": float(np.percentile(g, 5)), "p95": float(np.percentile(g, 95)),
            "clip_hi": float((g > 250).mean()), "clip_lo": float((g < 5).mean()), "rb": float(r / max(b, 1))}


def rot_to_gt(cyc, gt):
    best = None
    for k in range(4):
        r = np.roll(cyc, -k, 0)
        e = np.linalg.norm(r - gt, axis=1).max()
        if best is None or e < best[0]:
            best = (e, r, k)
    return best


@torch.no_grad()
def read(net, im, c, K):
    q, i = canonical_quad(c)
    cv = warp_canvas(im, q)
    x = ((torch.from_numpy(cv).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
    with torch.autocast("cuda", dtype=torch.float16):
        o = net(x, torch.from_numpy(nadir_canvas(c, K, q))[None].cuda())
    o = {k: v.float().cpu().numpy()[0] for k, v in o.items()}
    perm = canvas_perm(i)
    out = {k: np.zeros_like(v) for k, v in o.items()}
    for k in o:
        out[k][perm] = o[k]  # canvas cell order -> chess square order
    return out, cv


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    for a in ("ckpt", "arch", "items", "out"):
        ap.add_argument("--" + a, required=True)
    ap.add_argument("--board", default=None)
    a = ap.parse_args()
    items = json.load(open(a.items))
    net = make_net(a.arch).cuda().eval()
    net.load_state_dict(torch.load(a.ckpt, map_location="cpu"))
    bn = None
    if a.board:
        bn = BoardNet().cuda().eval()
        sd = torch.load(a.board, map_location="cpu")
        bn.load_state_dict(sd.get("model", sd) if isinstance(sd, dict) else sd)
    R = {k: [] for k in ("type", "emb", "lum", "occ", "det_type", "det_emb", "det_lum", "det_occ")}
    meta = []
    for n, it in enumerate(items):
        im = cv2.imread(it["path"])
        h, w = im.shape[:2]
        c = np.asarray(it["corners"], float)
        K = np.array(it["K"]) if it.get("K") else np.array([[(it.get("f") or focal_elev(c, w, h)[0]), 0, w / 2], [0, (it.get("f") or focal_elev(c, w, h)[0]), h / 2], [0, 0, 1.0]])
        o, cv = read(net, im, c, K)
        for k in ("type", "emb", "lum", "occ"):
            R[k].append(o[k])
        m = {"id": it["id"], "src": it.get("src", ""), "video": it.get("video", ""), "camera": it.get("camera", ""), "y": it["y"], "elev": focal_elev(c, w, h)[1], **light_stats(cv)}
        # detected corners
        m["det_ok"] = False
        if bn is not None:
            s = MAXSIDE / max(h, w)
            sm = cv2.resize(im, None, fx=s, fy=s, interpolation=cv2.INTER_AREA) if s < 1 else im
            s = min(s, 1.0)
            lb, A = letterbox(sm)
            pr = board_probs(bn, to_input(lb)[None])[0]
            fb = fit_board(pr, A)
            if fb["ok"]:
                cyc = fb["corners"] / s
                err, rr, k = rot_to_gt(cyc, c)
                sq = np.linalg.norm(c[1] - c[0]) / 8
                m.update(det_ok=True, det_err_px=float(err), det_err_sq=float(err / max(np.linalg.norm(c[1] - c[0]) / 8, 1)), det_rot=int(k), det_nmatch=fb["n_matched"], det_score=fb["score"])
                o2, _ = read(net, im, rr, K)
                for k2 in ("type", "emb", "lum", "occ"):
                    R["det_" + k2].append(o2[k2])
        if not m["det_ok"]:
            for k2 in ("type", "emb", "lum", "occ"):
                R["det_" + k2].append(np.full_like(o[k2], np.nan))
        meta.append(m)
        if n % 50 == 0:
            print(n, len(items), flush=True)
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    np.savez_compressed(a.out + ".npz", **{k: np.stack(v) for k, v in R.items()})
    json.dump(meta, open(a.out + ".meta.json", "w"))
