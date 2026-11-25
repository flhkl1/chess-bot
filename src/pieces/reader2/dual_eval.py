"""Dual pilot evaluation. Two commands:
  dump   : colour-blind TYPE model logits (64,7) per board with GT corners (GPU)   -> OUT.npz/.meta.json
  decode : colour step on top of the type model (v2 set transformer, final or snapshot) with the PRE-REGISTERED undecided rule, per-source table vs the control 13-class model.
Undecided rule (fixed before running): a board with < 4 occupied squares, or a piece with p(white) in (0.15, 0.85), is UNDECIDED (probe); for scoring only an undecided piece is
WHITE iff its Lab L* is above the median L* of the board's empty dark-parity squares (the stated fallback)."""
import argparse
import json
import os
import sys

import numpy as np

W = "/home/andrew/berkeley/cs180/final_project/chess-bot-percep-yolo"
sys.path[:0] = [W + "/src/pieces/reader2", W + "/src/pieces/backbones", W + "/src/pieces", W + "/src/pieces/real", W + "/src/pieces/real/stress", W + "/src"]
O = os.path.expanduser("~/.cache/claude-scratch/percep-model/out/")


def dump(ckpt, items_path, out):
    import cv2
    import torch

    import baseline_dump as bd
    from pose import focal_elev
    from train_type import NetType

    items = json.load(open(items_path))
    net = NetType("dinov2_b", pretrained=False).cuda().eval()
    net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(ckpt, map_location="cpu").items()})
    G, meta = [], []
    for it in items:
        im = cv2.imread(it["path"])
        h, w = im.shape[:2]
        c = np.asarray(it["corners"], float)
        f = it.get("f") or focal_elev(c, w, h)[0]
        K = np.array(it["K"]) if it.get("K") else np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        o, _ = bd.read(net, im, c, K)
        G.append(o["logits"])
        meta.append({"id": it["id"], "src": it.get("src", ""), "y": it["y"]})
    np.savez_compressed(out + ".npz", logits=np.stack(G))
    json.dump(meta, open(out + ".meta.json", "w"))


def decode(type_base, control_base, items_path, v2_ckpts, out):
    import cv2
    import torch

    import colour_v1 as CV
    import colour_v2 as V
    import failure_gallery as G

    items = {x["id"]: x for x in json.load(open(items_path))}
    TL = np.load(type_base + ".npz")["logits"]
    TM = json.load(open(type_base + ".meta.json"))
    CL = np.load(control_base + ".npz")["logits"].argmax(-1)
    CM = json.load(open(control_base + ".meta.json"))
    ci = {m["id"]: i for i, m in enumerate(CM)}
    nets = {}
    for name, p in v2_ckpts.items():
        n = V.make_model(); n.load_state_dict(torch.load(p)); n.eval(); nets[name] = n
    res = {}
    rows = {name: [] for name in nets}
    for i, m in enumerate(TM):
        it = items[m["id"]]
        y = np.array(it["y"])
        im = cv2.imread(it["path"])
        c = np.array(it["corners"], float)
        P = np.exp(TL[i] - TL[i].max(-1, keepdims=True)); P /= P.sum(-1, keepdims=True)
        typ = P.argmax(-1)
        occ = np.where(typ > 0)[0]
        ctrl = CL[ci[m["id"]]]
        # dark-square reference L*
        dark_empty = [k for k in range(64) if typ[k] == 0 and (k % 8 + k // 8) % 2 == 0]
        ref = float(np.median(CV.descriptors(im, c, dark_empty)[:, 0])) if len(dark_empty) >= 3 else None
        desc = CV.descriptors(im, c, occ) if len(occ) else np.zeros((0, 3))
        for name, net in nets.items():
            if len(occ):
                tok = torch.from_numpy(V.tokens(desc, typ[occ], occ))[None]
                with torch.no_grad():
                    pw = torch.sigmoid(net(tok, torch.zeros(1, len(occ), dtype=torch.bool)))[0].numpy()
            else:
                pw = np.zeros(0)
            und_board = len(occ) < 4
            und = np.array([und_board or (0.15 < p < 0.85) for p in pw]) if len(occ) else np.zeros(0, bool)
            white = pw > 0.5
            if len(occ) and und.any():
                lref = ref if ref is not None else float(np.nanmedian(desc[:, 0]))
                white = np.where(und, desc[:, 0] > lref, white)
            pred = np.zeros(64, int)
            pred[occ] = typ[occ] + 6 * (~white).astype(int)
            rows[name].append({"src": it["src"], "y": y, "pred": pred, "ctrl": ctrl, "und": int(und.sum()), "n_occ": len(occ), "typ_only": typ})
    BIN = {"fenit": lambda s: s == "fenit", "chessq": lambda s: s == "chessq", "kripner": lambda s: s.startswith("kripner"), "human45_fit": lambda s: s == "h45_fit", "human45_held": lambda s: s.startswith("h45_held")}

    def stat(rs, tag):
        ex = fl = ty = sq = ns = 0
        tyerr = 0
        for r in rs:
            v, p, y = r["y"] >= 0, r[tag], r["y"]
            ok = (p == y) | ~v
            ex += bool(ok.all()); sq += int((~ok).sum()); ns += int(v.sum())
            both = v & (p > 0) & (y > 0) & (p != y)
            tY, tP = np.where(y <= 6, y, y - 6), np.where(p <= 6, p, p - 6)
            fl += int((both & (tY == tP)).sum()); ty += int((both & (tY != tP)).sum())
            tyerr += int((v & ((np.where(p <= 6, p, p - 6)) != (np.where(y <= 6, y, y - 6)))).sum())
        return {"boards": len(rs), "exact": ex, "side_flips": fl, "type_errors": ty, "type_wrong_colour_ignored": tyerr, "wrong_squares": sq}
    for name in nets:
        res[name] = {}
        for bn, fn in BIN.items():
            rs = [r for r in rows[name] if fn(r["src"])]
            if rs:
                und = sum(r["und"] for r in rs); no = sum(r["n_occ"] for r in rs)
                res[name][bn] = {"dual": stat(rs, "pred"), "control13": stat(rs, "ctrl"), "undecided_pieces": und, "occupied_pred": no}
                d, c_ = res[name][bn]["dual"], res[name][bn]["control13"]
                print(f"{name:9s} {bn:13s} n={len(rs):3d} dual exact {d['exact']:3d} flips {d['side_flips']:4d} type {d['type_errors']:4d} typeWrong(colour ignored) {d['type_wrong_colour_ignored']:4d} undecided {und}/{no} | control exact {c_['exact']:3d} flips {c_['side_flips']:4d} type {c_['type_errors']:4d} typeWrong {c_['type_wrong_colour_ignored']:4d}")
    json.dump(res, open(out, "w"), indent=1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["dump", "decode"])
    ap.add_argument("--ckpt"); ap.add_argument("--items"); ap.add_argument("--out"); ap.add_argument("--type_base"); ap.add_argument("--control_base")
    ap.add_argument("--v2", action="append", default=[], help="name=path")
    a = ap.parse_args()
    if a.cmd == "dump":
        dump(a.ckpt, a.items, a.out)
    else:
        decode(a.type_base, a.control_base, a.items, dict(x.split("=", 1) for x in a.v2), a.out)
