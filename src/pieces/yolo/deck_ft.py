"""Full-board before/after deck (feh): one slide per board, panels = truth | each model; every square marked right (green), wrong (red, 'said/true'), colour-flipped (orange: right piece type, wrong colour).
Captions are named <slide>.png.txt (feh --info 'cat captions/$(basename %f).txt').   cwd = data checkout (Fenit/ChessQ images are read from there).
  python deck_ft.py --out DIR --models released=PREDS_DIR_TAG big=TAG bigft=TAG [--dino JSON:key] --h45 items_h45_split.json --n-h45 8 --n-fenit 4 --n-chessq 3 [--h45-ids id1,id2]
Each TAG is a WORK/preds/<tag> dir (infer_det.py output); decode = PR #19 rule at conf 0.25, GT corners."""
import argparse
import json
import os
import pickle
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ycommon as Y

NM = ["", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
GREEN, RED, ORANGE, GREY = (60, 200, 60), (40, 40, 230), (0, 150, 255), (200, 200, 200)


def decode(item, P, thr=0.25):
    d = P[item["id"]]
    cam = Y.camera(np.asarray(item["corners"], float), d["W"], d["H"], item.get("f"))
    k = d["det"]["conf"] >= thr
    return Y.decode(cam, (d["W"], d["H"]), d["det"]["xyxy"][k], d["det"]["cls"][k], d["det"]["conf"][k])[0]


def flipped(y, p):
    return y > 0 and p > 0 and (y - 1) % 6 == (p - 1) % 6 and (y > 6) != (p > 6)


def panel(item, pred, title, W=640):
    im = cv2.imread(item["path"])
    h, w = im.shape[:2]
    s = W / max(w, h)
    im = cv2.resize(im, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
    Hm = cv2.getPerspectiveTransform(Y.OUTER, (np.asarray(item["corners"], np.float32) * s).astype(np.float32))
    y = np.asarray(item["y"])
    ov = im.copy()
    nr = nw = nf = 0
    for sq in range(64):
        f, r = sq % 8, sq // 8
        q = cv2.perspectiveTransform(np.array([[[f, r], [f + 1, r], [f + 1, r + 1], [f, r + 1]]], np.float32), Hm)[0]
        if y[sq] < 0:
            col = GREY
        elif pred is None:
            col = GREEN if y[sq] > 0 else None
        elif pred[sq] == y[sq]:
            col, nr = (GREEN if y[sq] > 0 else None), nr + (y[sq] > 0)
        else:
            fl = flipped(y[sq], pred[sq])
            col = ORANGE if fl else RED
            nf, nw = nf + fl, nw + (not fl)
        if col is not None:
            cv2.fillPoly(ov, [q.astype(np.int32)], col)
    im = cv2.addWeighted(ov, 0.35, im, 0.65, 0)
    for sq in range(64):
        if y[sq] < 0:
            continue
        f, r = sq % 8, sq // 8
        c = cv2.perspectiveTransform(np.array([[[f + 0.5, r + 0.5]]], np.float32), Hm)[0][0]
        if pred is None:
            txt = NM[y[sq]] if y[sq] > 0 else ""
        elif pred[sq] != y[sq]:
            txt = f"{NM[pred[sq]] or '.'}/{NM[y[sq]] or '.'}"
        else:
            txt = ""
        if txt:
            cv2.putText(im, txt, (int(c[0]) - 10, int(c[1]) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(im, txt, (int(c[0]) - 10, int(c[1]) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)
    hh = 26
    bar = np.full((hh, im.shape[1], 3), 30, np.uint8)
    t = title if pred is None else f"{title}: {nw} wrong, {nf} colour-flipped"
    cv2.putText(bar, t, (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return np.vstack([bar, im]), (nw, nf)


def slide(item, preds, out, cap):
    ps, st = [], {}
    ps.append(panel(item, None, "truth (the user's labels)" if item["src"].startswith("h45") else "truth (set labels)")[0])
    for name, p in preds.items():
        pn, st[name] = panel(item, p, name)
        ps.append(pn)
    hmax = max(p.shape[0] for p in ps)
    ps = [cv2.copyMakeBorder(p, 0, hmax - p.shape[0], 0, 640 - p.shape[1], cv2.BORDER_CONSTANT) for p in ps]
    while len(ps) % 3:
        ps.append(np.zeros_like(ps[0]))
    img = np.vstack([np.hstack(ps[i : i + 3]) for i in range(0, len(ps), 3)])
    cv2.imwrite(out, img)
    open(f"{os.path.dirname(out)}/captions/{os.path.basename(out)}.txt", "w").write(cap + " | " + "; ".join(f"{k}: {v[0]} wrong + {v[1]} colour-flipped" for k, v in st.items()))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--work", default=Y.WORK)
    ap.add_argument("--models", nargs="+", required=True, help="name=tag")
    ap.add_argument("--dino", nargs="*", default=[], help="name=file.json:key")
    ap.add_argument("--h45", required=True)
    ap.add_argument("--h45-ids", default="")
    ap.add_argument("--n-h45", type=int, default=8)
    ap.add_argument("--n-fenit", type=int, default=4)
    ap.add_argument("--n-chessq", type=int, default=3)
    a = ap.parse_args()
    os.makedirs(f"{a.out}/captions", exist_ok=True)
    tags = dict(m.split("=") for m in a.models)
    P = {k: {s: pickle.load(open(f"{a.work}/preds/{t}/{s}.pkl", "rb")) for s in ("human45", "fenit", "chessq")} for k, t in tags.items()}
    dino = {}
    for d in a.dino:
        n, fk = d.split("=")
        f, k = fk.rsplit(":", 1)
        dino[n] = {r["id"]: np.asarray(r[k]) for r in json.load(open(f))}
    k = 0
    # human-45 held-out: spread over elevation, worst-for-released first is NOT used (selection must not flatter): evenly spaced by sorted id
    h45 = [i for i in json.load(open(a.h45)) if i["src"].startswith("h45_held")]
    ids = a.h45_ids.split(",") if a.h45_ids else None
    sel = [i for i in h45 if i["id"] in ids] if ids else [h45[j] for j in np.unique(np.linspace(0, len(h45) - 1, a.n_h45).round().astype(int))]
    for it in sel:
        preds = {n: decode(it, P[n]["human45"]) for n in tags}
        for n, d in dino.items():
            preds[n] = d[it["id"]]
        k += 1
        slide(it, preds, f"{a.out}/{k:02d}_h45_{os.path.basename(it['id'])[:-4]}.png", f"human-45 held-out board {os.path.basename(it['id'])} (not trained on)")
    fen = Y.load_fenit()
    for it in [fen[j] for j in np.unique(np.linspace(0, len(fen) - 1, a.n_fenit).round().astype(int))]:
        it = dict(it, y=np.asarray(it["y"]))
        k += 1
        slide(it, {n: decode(it, P[n]["fenit"]) for n in tags}, f"{a.out}/{k:02d}_fenit_{it['id']}.png", f"Fenit {it['id']} (unseen chess set, never trained on)")
    cq = [i for i in Y.load_chessq() if i["corners_ver"] is not None]
    for it in [cq[j] for j in np.unique(np.linspace(0, len(cq) - 1, a.n_chessq).round().astype(int))]:
        it = dict(it, corners=it["corners_ver"])
        k += 1
        slide(it, {n: decode(it, P[n]["chessq"]) for n in tags}, f"{a.out}/{k:02d}_chessq_{it['id']}.png", f"ChessQ-30 {it['id']} (unseen chess set)")
    print(k, "slides in", a.out)
