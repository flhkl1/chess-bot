"""YOLO11s piece detector (release yolo11s-pieces-v1, the robot runner's detector) on labelled boards with GROUND-TRUTH corners, decoded with PR #19's
rule (ycommon.decode: each box goes to the square whose rule box for its class has the highest IoU; threshold 0.25 as in #19).
  infer  : python yolo_human45.py infer --items items.json --weights yolo11s_detect_pieces.pt --out preds.pkl     (GPU; ultralytics from the AGPL --target install, internal use only)
  analyse: python yolo_human45.py analyse --items items.json --preds preds.pkl --reader13 EVAL13_BASE --reader2m BASELINE_DUMP --calib calib.json --out out.json
Per item the raw detections (conf >= 0.05, NMS iou 0.6, both agnostic and class-aware NMS) are stored, so the threshold and decoding are CPU-only."""
import argparse
import json
import os
import pickle
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "yolo"))
sys.path.insert(0, "/home/andrew/berkeley/cs180/final_project/yolo_pkgs")
import ycommon as Y  # noqa: E402

THR = 0.25


def infer(items_path, weights, out):
    from ultralytics import YOLO

    items = json.load(open(items_path))
    m = YOLO(weights)
    res = {}
    for it in items:
        d = {}
        for ag in (False, True):
            r = m.predict(it["path"], imgsz=640, conf=0.05, iou=0.6, agnostic_nms=ag, verbose=False, half=True, max_det=150)[0]
            d["agn" if ag else "cls"] = {"xyxy": r.boxes.xyxy.cpu().numpy(), "cls": r.boxes.cls.cpu().numpy().astype(int), "conf": r.boxes.conf.cpu().numpy()}
        h, w = r.orig_shape
        d["W"], d["H"] = w, h
        res[it["id"]] = d
    pickle.dump(res, open(out, "wb"))
    print("images", len(res))


def decode_item(it, d, key, thr=THR):
    c = np.asarray(it["corners"], float)
    cam = Y.camera(c, d["W"], d["H"], it.get("f"))
    p = d[key]
    k = p["conf"] >= thr
    pred, score = Y.decode(cam, (d["W"], d["H"]), p["xyxy"][k], p["cls"][k], p["conf"][k])
    el = Y.view_angles(c, d["W"], d["H"], it.get("f"))[0]
    return pred, el


def analyse(a):
    sys.path.insert(0, HERE)
    import calibrate as C
    import failure_gallery as G
    import baseline_report as br

    items = json.load(open(a.items))
    P = pickle.load(open(a.preds, "rb"))
    M13 = json.load(open(a.reader13 + ".meta.json"))
    L13 = np.load(a.reader13 + ".npz")["logits"]
    c = json.load(open(a.calib))["T_plus_class_bias"]
    R13 = C.apply(L13, c["T"], np.array(c["bias"])).argmax(-1)
    i13 = {m["id"]: i for i, m in enumerate(M13)}
    Zo = dict(np.load(a.reader2m + ".npz"))
    Mo = json.load(open(a.reader2m + ".meta.json"))
    Yall = np.array([x["y"] for x in items])
    Zo["_y"] = np.where(Yall < 0, 0, Yall)
    R2 = br.decode_all(Zo, "", "lum")
    io = {m["id"]: i for i, m in enumerate(Mo)}
    rows = []
    for it in items:
        y = np.array(it["y"])
        d = P[it["id"]]
        yo, el = decode_item(it, d, "cls")
        ya, _ = decode_item(it, d, "agn")
        r13, r2 = R13[i13[it["id"]]], R2[io[it["id"]]]
        # simplest hybrid (a): occupancy and colour from the reader; type from YOLO where both agree on occupancy, else the reader's own class
        def hybrid(rd):
            out = rd.copy()
            both = (rd > 0) & (yo > 0)
            ty = np.where(yo > 6, yo - 6, yo)
            out[both] = np.where(rd[both] > 6, ty[both] + 6, ty[both])
            return out
        rows.append({"id": it["id"], "src": it["src"], "el": el, "y": y, "yolo": yo, "yolo_agn": ya, "r13": r13, "r2m": r2, "hyb13": hybrid(r13), "hyb2m": hybrid(r2)})
    BINS = [("<45", 0, 45), ("45-60", 45, 60), ("60-75", 60, 75), (">=75", 75, 91)]

    def stat(sel, tag):
        n = len(sel)
        ex = fl = ty = sq = ns = pr_ok = pr_n = 0
        modes = {m: 0 for m in G.MODES}
        for r in sel:
            v, p, y = r["y"] >= 0, r[tag], r["y"]
            ok = (p == y) | ~v
            ex += bool(ok.all()); sq += int((ok & v).sum()); ns += int(v.sum())
            occ = v & (y > 0)
            pr_ok += int((occ & (p == y)).sum()); pr_n += int(occ.sum())
            for k in np.where(v & (p != y))[0]:
                mm = G.mode_of(int(y[k]), int(p[k])); modes[mm] += 1
        return {"boards": n, "squares_pct": 100 * sq / max(ns, 1), "pieces_right_pct": 100 * pr_ok / max(pr_n, 1), "exact_boards": ex, "side_flips": modes["side_flip"], "wrong_squares": ns - sq, "modes": modes}

    TAGS = [("yolo", "YOLO11s (#19 decode, class-aware NMS)"), ("yolo_agn", "YOLO11s agnostic NMS"), ("r2m", "2-means reader (default)"), ("r13", "13-class reader"), ("hyb13", "hybrid: 13-class occ+colour, YOLO type"), ("hyb2m", "hybrid: 2-means occ+colour, YOLO type")]
    out = {}
    for half in ("h45_fit", "h45_held"):
        hs = [r for r in rows if r["src"].startswith(half)]
        out[half] = {t: stat(hs, t) for t, _ in TAGS}
        for bn, lo, hi in BINS:
            b = [r for r in hs if lo <= r["el"] < hi]
            if b:
                out[f"{half}|{bn}"] = {t: stat(b, t) for t, _ in TAGS}
    json.dump(out, open(a.out, "w"), indent=1)
    for k, v in out.items():
        print(f"== {k} ({v['yolo']['boards']} boards)")
        for t, name in TAGS:
            s = v[t]
            print(f"  {name:42s} squares {s['squares_pct']:5.1f}%  pieces right {s['pieces_right_pct']:5.1f}%  exact {s['exact_boards']:2d}/{s['boards']:2d}  flips {s['side_flips']:3d}  wrong {s['wrong_squares']:4d}  modes {s['modes']}")
    json.dump([{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in r.items()} for r in rows], open(a.out.replace(".json", "_rows.json"), "w"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["infer", "analyse"])
    ap.add_argument("--items"); ap.add_argument("--weights"); ap.add_argument("--out"); ap.add_argument("--preds")
    ap.add_argument("--reader13"); ap.add_argument("--reader2m"); ap.add_argument("--calib")
    a = ap.parse_args()
    infer(a.items, a.weights, a.out) if a.cmd == "infer" else analyse(a)
