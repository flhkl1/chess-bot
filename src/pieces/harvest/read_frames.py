# ruff: noqa
"""Read every frame of a scan dir: refined board candidates (BoardNet r2 + lattice fit; axis-aligned 2D overlays flagged), and for each candidate the 13-class read of the 64 squares
under the 4 possible a1 corners (ViT-S multiset, upright crops). No labels used here. Output jsonl: {id, shape, cands:[{quad, inliers, rms, overlay, reads:[4x64 ints], occ4:[4x64]}]}
  python read_frames.py --frames DIR --out FILE.jsonl [--roi x0,y0,x1,y1]   (roi: ignore candidates whose centre is outside; px of the frame)"""
import argparse, json, os, sys, time
import cv2, numpy as np, torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "multiset"), os.path.join(HERE, "..", "real", "stress"), os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas
from infer import decode_board
from models import BoardNet
from multiscale_detect import candidates
from refine import quad_ok, refine
from pose import nadir_canvas

PIECES = "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/multiset"


def is_overlay(q):
    """2D overlay boards are axis-aligned squares: every edge within 1.5 deg of the x or y axis."""
    q = np.asarray(q, float)
    for i in range(4):
        d = q[(i + 1) % 4] - q[i]
        a = abs(np.degrees(np.arctan2(d[1], d[0]))) % 90
        if min(a, 90 - a) > 1.5:
            return False
    return True


@torch.no_grad()
def read_quad(net, im, rl):
    h, w = im.shape[:2]
    qq, i = canonical_quad(rl)
    x = ((torch.from_numpy(warp_canvas(im, qq)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
    f = float(max(h, w))
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    with torch.autocast("cuda", dtype=torch.float16):
        o = net(x, torch.from_numpy(nadir_canvas(rl, K, qq))[None].cuda())
    oc = {k: v.float().cpu().numpy()[0] for k, v in o.items()}
    reads = []
    for k in range(4):
        _, ik = canonical_quad(np.roll(rl, -k, axis=0))
        typ, side, occ, cl = decode_board(oc, canvas_perm(ik), "lum")
        reads.append(np.where(typ == 0, 0, typ + 6 * (side == 1)).astype(int).tolist())
    return reads


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--zooms", default="1.0")
    ap.add_argument("--crops", default="", help="name=x0,y0,x1,y1;name=... regions of the frame searched separately (small boards / overlays); quads are returned in frame px")
    ap.add_argument("--board", default=f"{PIECES}/board_r2/board.pt")
    ap.add_argument("--ckpt", default=f"{PIECES}/cls/vits_upright/squares.pt")
    a = ap.parse_args()
    zooms = tuple(float(z) for z in a.zooms.split(","))
    bn = BoardNet().cuda().eval(); bn.load_state_dict(torch.load(a.board))
    net = make_net("dinos-ft-upright").cuda().eval(); net.load_state_dict(torch.load(a.ckpt))
    done = set()
    if os.path.exists(a.out):
        done = {json.loads(l)["id"] for l in open(a.out)}
    fs = sorted(f for f in os.listdir(a.frames) if f.endswith(".jpg") and f[:-4] not in done)
    t0 = time.time()
    with open(a.out, "a") as fo:
        for n, f in enumerate(fs):
            im = cv2.imread(f"{a.frames}/{f}")
            if im is None:
                continue
            res = {"id": f[:-4], "shape": list(im.shape[:2]), "cands": []}
            regions = [("full", 0, 0, im.shape[1], im.shape[0])] if not a.crops else [(c.split("=")[0],) + tuple(int(v) for v in c.split("=")[1].split(",")) for c in a.crops.split(";")]
            try:
                for tag, x0, y0, x1, y1 in regions:
                    sub = np.ascontiguousarray(im[y0:y1, x0:x1])
                    seen = []
                    for c, nm in candidates(bn, sub, zooms=zooms):
                        if not quad_ok(c, sub.shape):
                            continue
                        q, info = refine(sub, c)
                        if not info.get("accepted") or any(np.abs(q - s_).max() < 3 for s_ in seen):
                            continue
                        seen.append(q)
                        rl = order_ccw_visual(np.asarray(q, float))
                        res["cands"].append({"tag": tag, "quad": (rl + [x0, y0]).tolist(), "inliers": int(info["inliers"]), "rms": float(info["rms_sq"]), "overlay": bool(is_overlay(rl)), "reads": read_quad(net, sub, rl)})
            except Exception as e:
                res["error"] = repr(e)[:100]
            fo.write(json.dumps(res) + "\n")
            if n % 25 == 0:
                fo.flush(); print(n, len(fs), f"{time.time()-t0:.0f}s", flush=True)
