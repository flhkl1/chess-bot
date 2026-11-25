"""Per-square features for set-adaptation episodes (cb-9r03). One GPU pass over boards, saved as memmaps.

Items JSON: list of {id, path, corners (a1,h1,h8,a8 px), role: "plain" | "support", y?: 64 labels}.
Per VIEW (a board; support boards also get --naug augmented views: corner jitter <= ~3% of a square + real-photo photometric aug):
  logits (V,64,13) raw 13-class logits of the base reader (squares13.pt)   h (V,64,512) head embedding   f (V,64,1536) trunk feature before the head
  g (V,64,768) generic (not chess-tuned) DINOv2-B mean patch feature    gray (V,64,48,36) uint8 crop for template matching
Squares are in chess order (a1 = 0). `--keep` selects arrays (training episodes only need logits,h).
  python extract.py --items items.json --out OUTDIR/name --ckpt squares13.pt [--naug 12] [--keep logits,h,f,g,gray]"""
import argparse, json, os, sys, time
import cv2, numpy as np, torch
import torch.nn.functional as F

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.join(HERE, "..")
sys.path[:0] = [os.path.join(P, "reader2"), os.path.join(P, "backbones"), os.path.join(P, "real", "stress"), P, os.path.join(P, "..", "..")]
from data import canonical_quad, canvas_perm, photometric, warp_canvas
from pose import focal_elev, nadir_canvas
from train13 import Net13

SHAPES = {"logits": (13, np.float32), "h": (512, np.float16), "f": (1536, np.float16), "g": (768, np.float16), "gray": ((48, 36), np.uint8)}


@torch.no_grad()
def views_of(net, gen, im, c, K, rng, naug, keep):
    """Return list of dicts of arrays (64 squares, chess order) for the clean view and `naug` augmented views."""
    sq = np.linalg.norm(c[1] - c[0]) / 8
    outs = []
    for v in range(1 + naug):
        cc = c if v == 0 else c + rng.normal(0, 0.012 * sq, c.shape)
        q, i = canonical_quad(cc)
        cv = warp_canvas(im, q)
        if v:
            cv = photometric(cv, rng, 0.6)
        x = ((torch.from_numpy(cv).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
        nad = torch.from_numpy(nadir_canvas(cc, K, q))[None].cuda()
        n = net.net
        with torch.autocast("cuda", dtype=torch.float16):
            crops = n.cut_upright((x * 0.25 + 0.5)[:, [2, 1, 0]].float(), nad)
            f = n.features(crops)
            h = n.head(f)
            o = {"logits": n.cls(h), "h": h, "f": f}
            if "g" in keep:
                o["g"] = gen.features(crops)[:, 768:]
            if "gray" in keep:
                gr = crops.float().mean(1, keepdim=True)
                o["gray"] = (F.interpolate(gr, size=(48, 36), mode="area") * 255).clamp(0, 255).squeeze(1)
        perm = canvas_perm(i)
        d = {}
        for k in keep:
            a = o[k].float().cpu().numpy()
            b = np.zeros_like(a)
            b[perm] = a
            d[k] = b.astype(SHAPES[k][1])
        outs.append(d)
    return outs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--items", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--arch", default="dinov2_b")
    ap.add_argument("--naug", type=int, default=12)
    ap.add_argument("--keep", default="logits,h,f,g,gray")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    keep = a.keep.split(",")
    items = json.load(open(a.items))
    net = Net13(a.arch, pretrained=False).cuda().eval()
    net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(a.ckpt, map_location="cpu").items()})
    gen = None
    if "g" in keep:
        from bbnets import BackboneNet
        gen = BackboneNet(a.arch, pretrained=True).cuda().eval()
    V = sum(1 + (a.naug if it.get("role") == "support" else 0) for it in items)
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    mm = {}
    for k in keep:
        s, dt = SHAPES[k]
        shp = (V, 64) + ((s,) if isinstance(s, int) else s)
        mm[k] = np.lib.format.open_memmap(f"{a.out}.{k}.npy", mode="w+", dtype=dt, shape=shp)
    rng = np.random.default_rng(a.seed)
    meta, t0, v = [], time.time(), 0
    for n, it in enumerate(items):
        im = cv2.imread(it["path"])
        if im is None:
            raise SystemExit(f"cannot read {it['path']}")
        h, w = im.shape[:2]
        c = np.asarray(it["corners"], float)
        f = it.get("f") or focal_elev(c, w, h)[0]
        K = np.array(it["K"]) if it.get("K") else np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        na = a.naug if it.get("role") == "support" else 0
        for j, d in enumerate(views_of(net, gen, im, c, K, rng, na, keep)):
            for k in keep:
                mm[k][v] = d[k]
            meta.append({"id": it["id"], "aug": j, "y": it.get("y")})
            v += 1
        if n % 50 == 0:
            print(f"{n}/{len(items)} views {v}/{V} {time.time() - t0:.0f}s", flush=True)
    for m in mm.values():
        m.flush()
    json.dump(meta, open(a.out + ".meta.json", "w"))
    print(f"done {len(items)} boards {V} views in {time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
    main()
