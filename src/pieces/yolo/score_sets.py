# ruff: noqa: SIM115
"""Decode stored YOLO outputs (infer.py) into 64-square boards and score every set, CPU only. cwd = data checkout.
  python score_sets.py --tag s [--thr 0.3] [--sets ...]      -> OUT/scores_<tag>.json (+ rows in OUT/rows_<tag>/<set>.json)
Variants per set:  a = YOLO-detect on the SAME corners the ViT-S used (isolates the piece model);  b = fully YOLO (YOLO-pose corners + orientation, focal from the corners, YOLO-detect);
b_free = b with the best of the 4 rotations by the ground-truth occupancy (oracle orientation, like the ViT-S rules eval; shown where orientation is unknown).  Boards where no board is found score 0 squares (failure).
ViT-S rows come from the stored baseline files (paired by photo id)."""
import argparse
import json
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scorelib as S
import ycommon as Y

ZERO = [0] * 64


def decode_with(corners, p, f, thr):
    """corners (4,2) oriented a1,h1,h8,a8 -> pred (64,)"""
    d = p["det"]
    m = d["conf"] >= thr
    cam = Y.camera(corners, p["W"], p["H"], f)
    pred, _ = Y.decode(cam, (p["W"], p["H"]), d["xyxy"][m], d["cls"][m], d["conf"][m])
    return pred


def best_rot(corners, p, f, thr, y):
    best = None
    for k in range(4):
        pred = decode_with(np.roll(corners, -k, axis=0), p, f, thr)
        ag = int(((pred > 0) == (np.asarray(y) > 0)).sum())
        if best is None or ag > best[0]:
            best = (ag, pred, k)
    return best[1], best[2]


def pose_corners(p):
    if p["pose"] is None:
        return None
    kp = np.asarray(p["pose"]["kp"], float)
    return kp if (kp > 0).any() else None


def refined(path, pc):
    """YOLO-pose corners + the project's lattice refinement (src/pieces/real/stress/refine.py, sub-pixel X-corners + RANSAC homography); falls back to the raw pose corners when the refinement is not accepted.
    Returns (corners oriented like pc, accepted)."""
    import cv2

    from refine import quad_ok, refine

    im = cv2.imread(path)
    if not quad_ok(np.asarray(pc, float), im.shape):
        return pc, False
    q, info = refine(im, np.asarray(pc, float))
    if not info.get("accepted"):
        return pc, False
    q = np.asarray(q, float)
    # the refinement returns the quad in some cyclic order: keep the pose net's labelling (nearest corner)
    k = min(range(4), key=lambda k: np.linalg.norm(np.roll(q, -k, axis=0) - pc, axis=1).sum())
    from data import order_ccw_visual

    q = np.roll(order_ccw_visual(q), -k, axis=0)
    k = min(range(4), key=lambda k: np.linalg.norm(np.roll(q, -k, axis=0) - pc, axis=1).sum())
    return np.roll(q, -k, axis=0), True


def angles(corners, p, f):
    if corners is None:
        return None, None
    return Y.view_angles(corners, p["W"], p["H"], f)


def rows_gt_set(items, preds, thr, vit=None):
    """sets with oriented ground-truth (or validated) corners"""
    rows, errs_o, errs_f, errs_ro, errs_rf = [], [], [], [], []
    for it in items:
        p = preds[it["id"]]
        c, f, y = it["corners"], it.get("f"), it["y"]
        e, a = angles(c, p, f)
        r = {"id": it["id"], "y": y.tolist(), "elev": e, "az": a, "src": it.get("src", ""), "video": it.get("video", ""), "pred": decode_with(c, p, f, thr).tolist()}
        pc = pose_corners(p)
        if pc is None:
            r["pred_b"], r["pred_b_free"], r["pred_br"] = ZERO, ZERO, ZERO
            errs_o.append(np.inf)
            errs_f.append(np.inf)
            errs_ro.append(np.inf)
            errs_rf.append(np.inf)
        else:
            r["pred_b"] = decode_with(pc, p, None, thr).tolist()
            r["pred_b_free"] = best_rot(pc, p, None, thr, y)[0].tolist()
            errs_o.append(S.corner_err(pc, c, True))
            errs_f.append(S.corner_err(pc, c, False))
            qr, ok = refined(it["path"], pc)
            r["pred_br"] = decode_with(qr, p, None, thr).tolist()
            r["refined_ok"] = bool(ok)
            errs_ro.append(S.corner_err(qr, c, True))
            errs_rf.append(S.corner_err(qr, c, False))
        if vit is not None and it["id"] in vit:
            r["vit"] = list(map(int, vit[it["id"]]))
        rows.append(r)
    return rows, {"oriented": S.corner_stats(errs_o), "orientation_free": S.corner_stats(errs_f), "refined_oriented": S.corner_stats(errs_ro), "refined_orientation_free": S.corner_stats(errs_rf)}


def vit_lookups():
    R = "results/pieces/multiset/eval/multiset_vits_upright"
    out = {}
    out["video_test"] = {f"{r['src']}_{r['id']}": r["pred"] for r in json.load(open(f"{R}/video_test.rows.json"))}
    out["fenit"] = {f"fenit_{r['id']}": r["pred"] for r in json.load(open("results/pieces/real/stress/fenit/fenit_all_multiset_vits_upright.json"))}
    P = pickle.load(open(f"{R}/chessred_eval/preds.pkl", "rb"))[("gt", "lum")]
    out["chessred_test"] = {f"chessred_{i}": np.where(t == 0, 0, t + 6 * (s == 1)).tolist() for i, (t, s) in P.items()}
    return out


def rows_chessq(items, preds, thr):
    """returns {'chessq_ver30': rows, 'chessq_auto50': rows}"""
    ver, auto = [], []
    errs_v_o, errs_v_f, errs_a, errs_ro, errs_rf = [], [], [], [], []
    for it in items:
        p = preds[it["id"]]
        y = it["y"]
        pc = pose_corners(p)
        pred_b = decode_with(pc, p, None, thr).tolist() if pc is not None else ZERO
        pred_bf = best_rot(pc, p, None, thr, y)[0].tolist() if pc is not None else ZERO
        qr = refined(it["path"], pc)[0] if pc is not None else None
        pred_br = decode_with(qr, p, None, thr).tolist() if qr is not None else ZERO
        if it["corners_ver"] is not None:
            c = it["corners_ver"]
            e, a = angles(c, p, None)
            ver.append({"id": it["id"], "set": it["set"], "y": y.tolist(), "elev": e, "az": a, "pred": decode_with(c, p, None, thr).tolist(), "pred_b": pred_b, "pred_b_free": pred_bf, "pred_br": pred_br, "vit": it["vit_ver"].tolist()})
            errs_ro.append(S.corner_err(qr, c, True) if qr is not None else np.inf)
            errs_rf.append(S.corner_err(qr, c, False) if qr is not None else np.inf)
            errs_v_o.append(S.corner_err(pc, c, True) if pc is not None else np.inf)
            errs_v_f.append(S.corner_err(pc, c, False) if pc is not None else np.inf)
        c = it["corners_auto"]
        ref = c if c is not None else pc
        e, a = angles(ref, p, None)
        auto.append({"id": it["id"], "set": it["set"], "y": y.tolist(), "elev": e, "az": a, "pred": decode_with(c, p, None, thr).tolist() if c is not None else ZERO, "pred_b": pred_b, "pred_b_free": pred_bf, "pred_br": pred_br,
                     "vit": it["vit_auto"].tolist() if c is not None else ZERO})
    return {"chessq_ver30": ver, "chessq_auto50": auto}, {"oriented": S.corner_stats(errs_v_o), "orientation_free": S.corner_stats(errs_v_f), "refined_oriented": S.corner_stats(errs_ro), "refined_orientation_free": S.corner_stats(errs_rf)}


def rows_video_all(items, preds, thr):
    """all fetched test frames: FEN orientation (a1 unknown) -> orientation by the best of 4 rotations (occupancy agreement with the FEN) for every method, as in the rules eval"""
    import move_reader as MR

    rows = []
    for it in items:
        p = preds[it["id"]]
        y, v = it["y"], it["vit"]
        r = {"id": it["id"], "y": y.tolist(), "src": it["src"], "video": it["video"]}
        if v is None:
            r.update(vit=ZERO, pred=ZERO, elev=None, az=None)
        else:
            k = max(range(4), key=lambda k: int(((1 - v["A"][k][:, 0].astype(float) > 0.5) == (y > 0)).sum()))
            r["vit"] = MR.p13(v["A"][k], 1.5, 4.0).argmax(1).tolist()
            c = np.roll(np.asarray(v["rolled"], float), -k, axis=0)
            f = None
            r["elev"], r["az"] = angles(c, p, f)
            r["pred"], _ = best_rot(np.asarray(v["rolled"], float), p, f, thr, y)
            r["pred"] = r["pred"].tolist()
        pc = pose_corners(p)
        if pc is None:
            r["pred_b"] = r["pred_b_free"] = r["pred_br"] = ZERO
        else:
            r["pred_br"] = best_rot(refined(it["path"], pc)[0], p, None, thr, y)[0].tolist()
            r["pred_b_free"] = best_rot(pc, p, None, thr, y)[0].tolist()
            r["pred_b"] = r["pred_b_free"]  # orientation is not comparable with the FEN's: only the free version exists here
            if r.get("elev") is None:
                r["elev"], r["az"] = angles(pc, p, None)
        rows.append(r)
    return rows


def rows_auto(items, preds, thr, auto, base_rows):
    """Fenit / ChessReD test on the ViT-S pipeline's AUTOMATIC corners (round-2 BoardNet + refinement): YOLO-detect and the ViT-S on the same corners, orientation = best of 4 rotations by occupancy agreement with the ground truth for
    each method separately (as in the rules eval); boards without an automatic board score 0 for both. pred_b / pred_br = fully-YOLO rows of the same photos."""
    import move_reader as MR

    base = {r["id"]: r for r in base_rows}
    rows = []
    for it in items:
        y, p, v = it["y"], preds[it["id"]], auto.get(it["id"])
        b = base[it["id"]]
        r = {"id": it["id"], "y": y.tolist(), "elev": b["elev"], "az": b["az"], "pred_b": b["pred_b"], "pred_br": b.get("pred_br", ZERO), "pred_b_free": b["pred_b_free"]}
        if v is None:
            r.update(pred=ZERO, vit=ZERO)
        else:
            k = max(range(4), key=lambda k: int(((1 - v["A"][k][:, 0].astype(float) > 0.5) == (y > 0)).sum()))
            r["vit"] = MR.p13(v["A"][k], 1.5, 4.0).argmax(1).tolist()
            r["pred"] = best_rot(np.asarray(v["rolled"], float), p, it.get("f"), thr, y)[0].tolist()
        rows.append(r)
    return rows


def choose_thr(preds_dir):
    """confidence threshold from the VALIDATION sets only (video val + ChessReD val, ground-truth corners): maximise mean squares right"""
    best = None
    sets = [("video_val", Y.load_video_items("items_cls_val")), ("chessred_val", Y.load_chessred("val"))]
    res = {}
    for thr in (0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5, 0.6):
        tot = []
        for name, items in sets:
            p = pickle.load(open(f"{preds_dir}/{name}.pkl", "rb"))
            for it in items:
                pr = decode_with(it["corners"], p[it["id"]], it.get("f"), thr)
                tot.append((pr == it["y"]).mean())
        res[thr] = float(np.mean(tot))
        if best is None or res[thr] > best[1]:
            best = (thr, res[thr])
    print("threshold search on val:", res, "->", best[0])
    return best[0], res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--thr", type=float, default=None)
    ap.add_argument("--part", default="", help="suffix of the output file (parallel jobs): scores_<tag>__<part>.json")
    ap.add_argument("--sets", default="video_test,video_all_yunker,video_all_chessflow,chessred_test,chessred_val,fenit,chessq,video_val,video_train_fit,chessred_train")
    a = ap.parse_args()
    pd_ = f"{Y.WORK}/preds/{a.tag}"
    thr, thr_search = (a.thr, None) if a.thr else choose_thr(pd_)
    vit = vit_lookups()
    out = {"tag": a.tag, "thr": thr, "thr_search_val": thr_search, "sets": {}}
    os.makedirs(f"{Y.OUT}/rows_{a.tag}", exist_ok=True)
    outname = f"scores_{a.tag}" + (f"__{a.part}" if a.part else "")
    GT = {"video_test": lambda: Y.load_video_items("items_test"), "video_val": lambda: Y.load_video_items("items_cls_val"), "chessred_test": lambda: Y.load_chessred("test"), "chessred_val": lambda: Y.load_chessred("val"),
          "chessred_train": lambda: Y.load_chessred("train"), "fenit": Y.load_fenit, "video_train_fit": Y.train_fit}
    for name in a.sets.split(","):
        if not os.path.exists(f"{pd_}/{name}.pkl"):
            print("skip", name)
            continue
        preds = pickle.load(open(f"{pd_}/{name}.pkl", "rb"))
        res = {}
        if name in GT:
            items_ = GT[name]()
            rows, corners = rows_gt_set(items_, preds, thr, vit.get(name))
            res["corners"] = corners
            groups = {name: rows}
            if os.path.exists(f"{Y.WORK}/auto_{name}.pkl"):
                groups[name + "_auto"] = rows_auto(items_, preds, thr, pickle.load(open(f"{Y.WORK}/auto_{name}.pkl", "rb")), rows)
        elif name == "chessq":
            groups, corners = rows_chessq(Y.load_chessq(), preds, thr)
            res["corners_ver30"] = corners
        elif name.startswith("video_all_"):
            groups = {name: rows_video_all(Y.load_video_all(name.split("_")[-1]), preds, thr)}
        else:
            continue
        for g, rows in groups.items():
            json.dump(rows, open(f"{Y.OUT}/rows_{a.tag}/{g}.json", "w"))
            o = {"yolo_a": S.full_report(rows, "pred"), "yolo_b": S.full_report(rows, "pred_b")}
            if any("pred_br" in r for r in rows):
                o["yolo_b_refined"] = S.full_report(rows, "pred_br")
            if any("pred_b_free" in r for r in rows):
                o["yolo_b_free"] = S.summarize(rows, "pred_b_free")
            if any("vit" in r for r in rows):
                rv = [r for r in rows if "vit" in r]
                o["vit"] = S.full_report(rv, "vit")
                o["paired_a_vs_vit"] = S.paired(rv, rv, "pred", "vit")
                o["paired_b_vs_vit"] = S.paired(rv, rv, "pred_b", "vit")
                if "pred_br" in rv[0]:
                    o["paired_br_vs_vit"] = S.paired(rv, rv, "pred_br", "vit")
            res[g] = o
            s = o["yolo_a"]["all"]
            print(g, "n", s["n"], "a:", s["squares"], s["pieces"], s["exact"], "| b:", o["yolo_b"]["all"]["squares"], o["yolo_b"]["all"]["exact"], "| vit:", o.get("vit", {}).get("all", {}).get("squares"), flush=True)
        out["sets"][name] = res
    json.dump(out, open(f"{Y.OUT}/{outname}.json", "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
