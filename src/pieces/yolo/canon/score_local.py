"""Score a YOLO piece model (detect or pose) on the labelled test sets that live in the repo, with ground-truth corners.

  python score_local.py --weights W.pt --tag NAME [--crop canon|none] [--imgsz 800] [--sets fenit,chessq,chessred_test,video_test,kripner] [--out DIR]

Per image the raw detections are stored (conf >= 0.05, NMS iou 0.6, class-aware as in PR #19), then decoded on the CPU:
  iou  : PR #19's rule (ycommon.decode: each box goes to the square whose rule box for its class has the highest IoU), threshold 0.25
  base : pose models only: the square that holds the base keypoint (canon.decode_base), threshold 0.25
Metrics per set: squares right %, pieces right % (occupied squares), boards fully right %, and the error modes
(piece read as empty, empty read as piece, side flip = right type wrong colour, wrong type).
Kripner (one white king, arm parked over files g-h): king square called occupied / called K on files a-f, false pieces per frame on a-f.
rig_overhead / rig_diagonal: the nov21 rig frames with labels checked by eye (rig_nov21.py); add them to --sets by name.
--crop none reproduces the published protocol (the whole photo at --imgsz); --crop canon feeds canon.canon_box.
"""
import argparse
import json
import os
import pickle
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canon as C  # noqa: E402

Y = C.Y
THR = 0.25
PUBLISHED = {  # released yolo11s-pieces-v1, whole photo at 640, RESULTS.md "YOLO11 results" column (a) / docs/yolo_finetune_results.md
    "video_test": "99.29 / 98.54 / 68.2", "chessred_test": "99.86 / 99.65 / 93.8", "fenit": "93.39 / 70.20 / 13.0", "chessq": "88.39 / 66.94 / 3.3",
    "kripner": "K square occupied 77.7%, called K 76.6% (a-f files)",
}


def infer(model, items, crop, imgsz, pose, device=None):
    out = {}
    t0 = time.time()
    for n, it in enumerate(items):
        im = it["image"] if it.get("image") is not None else cv2.imread(it["path"])
        H, W = im.shape[:2]
        x0 = y0 = 0
        if crop == "canon":
            cam = Y.camera(it["corners"], W, H, it.get("f"))
            x0, y0, x1, y1 = C.canon_box(cam, W, H)
            im = im[y0:y1, x0:x1]
        r = model.predict(im, imgsz=imgsz, conf=0.05, iou=0.6, verbose=False, max_det=150, device=device)[0]
        d = {"W": W, "H": H, "xyxy": r.boxes.xyxy.cpu().numpy() + [x0, y0, x0, y0], "cls": r.boxes.cls.cpu().numpy().astype(int), "conf": r.boxes.conf.cpu().numpy()}
        if pose and r.keypoints is not None and len(r.boxes):
            d["kp"] = r.keypoints.xy.cpu().numpy() + [x0, y0]
            d["kpc"] = r.keypoints.conf.cpu().numpy() if r.keypoints.conf is not None else np.ones(d["kp"].shape[:2])
        elif pose:
            d["kp"], d["kpc"] = np.zeros((0, 2, 2)), np.zeros((0, 2))
        out[it["id"]] = d
        if n % 200 == 0:
            print(f"  {n}/{len(items)} {time.time() - t0:.0f}s", flush=True)
    return out


def decode(it, d, how, thr=THR):
    k = d["conf"] >= thr
    if how == "base":
        return C.decode_base(it["corners"], d["kp"][k][:, 0], d["cls"][k], d["conf"][k])[0]
    cam = Y.camera(it["corners"], d["W"], d["H"], it.get("f"))
    return Y.decode(cam, (d["W"], d["H"]), d["xyxy"][k], d["cls"][k], d["conf"][k])[0]


def modes(y, p):
    occ, pocc = y > 0, p > 0
    same_type = occ & pocc & ((y - 1) % 6 == (p - 1) % 6)
    return {"piece_read_empty": int((occ & ~pocc).sum()), "empty_read_piece": int((~occ & pocc).sum()), "side_flip": int((same_type & (y != p)).sum()), "wrong_type": int((occ & pocc & ~same_type).sum())}


def summarize(items, preds, seed=0, nb=1000):
    ok = np.array([(it["y"] == p).sum() for it, p in zip(items, preds)])
    occ = np.array([(it["y"] > 0).sum() for it in items])
    okp = np.array([((it["y"] == p) & (it["y"] > 0)).sum() for it, p in zip(items, preds)])
    ex = (ok == 64).astype(float)
    rng = np.random.default_rng(seed)
    B = [rng.integers(0, len(items), len(items)) for _ in range(nb)]
    ci = lambda fn: [round(float(np.percentile([fn(b) for b in B], q)), 2) for q in (2.5, 97.5)]  # noqa: E731
    sq = lambda b: 100 * ok[b].sum() / (64 * len(b))  # noqa: E731
    pc = lambda b: 100 * okp[b].sum() / max(occ[b].sum(), 1)  # noqa: E731
    exf = lambda b: 100 * ex[b].mean()  # noqa: E731
    a = np.arange(len(items))
    m = {}
    for it, p in zip(items, preds):
        for key, v in modes(it["y"], p).items():
            m[key] = m.get(key, 0) + v
    return {"n": len(items), "squares": round(sq(a), 2), "squares_ci": ci(sq), "pieces": round(pc(a), 2), "pieces_ci": ci(pc), "exact": round(exf(a), 2), "exact_ci": ci(exf), "wrong_squares": int(64 * len(items) - ok.sum()), "modes": m}


def kp_error(items, P, thr=THR):
    """Pose models. Every labelled piece is matched to the detection whose box overlaps its rule box most (IoU >= 0.3, conf >= thr).
    base: distance on the board plane between the predicted base point and the square centre, in squares (the label puts every piece on the centre,
          real pieces are not, so this has a floor above 0);
    top : image distance between the predicted top point and the rule top point, in units of the local square size (sqrt of the square's image area)."""
    be, te, n = [], [], 0
    for it in items:
        d = P[it["id"]]
        k = d["conf"] >= thr
        boxes, kp = d["xyxy"][k], d["kp"][k]
        cam = Y.camera(it["corners"], d["W"], d["H"], it.get("f"))
        Hib = C.img_to_board(it["corners"])
        for s in np.flatnonzero(it["y"] > 0):
            f, r, typ = int(s) % 8, int(s) // 8, (int(it["y"][s]) - 1) % 6 + 1
            n += 1
            if len(boxes) == 0:
                continue
            iou = Y.iou_mat(Y.piece_box(cam, f, r, typ)[None], boxes)[0]
            j = int(np.argmax(iou))
            if iou[j] < 0.3:
                continue
            B = C.to_board(Hib, kp[j, 0][None])[0]
            be.append(float(np.hypot(B[0] - (f + 0.5), B[1] - (r + 0.5))))
            lab, _ = C.piece_kpts(cam, f, r, typ)
            q, _ = Y.project(cam, np.array([[f, r, 0.0], [f + 1, r, 0.0], [f + 1, r + 1, 0.0], [f, r + 1, 0.0]]))
            te.append(float(np.hypot(*(kp[j, 1] - lab[1])) / max(np.sqrt(abs(cv2.contourArea(q.astype(np.float32)))), 1e-6)))
    if not be:
        return {"pieces": n, "matched": 0}
    be, te = np.array(be), np.array(te)
    return {"pieces": n, "matched": len(be), "base_median": round(float(np.median(be)), 4), "base_p90": round(float(np.percentile(be, 90)), 4), "base_over_half": round(100 * float((be > 0.5).mean()), 2),
            "top_median": round(float(np.median(te)), 4), "top_p90": round(float(np.percentile(te, 90)), 4)}


def kripner(items, preds):
    """a-f files only (file index 0..5); the arm is parked over g-h."""
    n = occ = isk = fp = 0
    for it, p in zip(items, preds):
        s = int(np.argmax(it["y"] > 0)) if (it["y"] > 0).any() else None
        af = np.array([sq % 8 <= 5 for sq in range(64)])
        if s is not None and s % 8 <= 5:
            n += 1
            occ += p[s] > 0
            isk += p[s] == 6
        fp += int(((p > 0) & af & (it["y"] == 0)).sum())
    return {"frames": len(items), "king_frames_af": n, "king_square_occupied": round(100 * occ / max(n, 1), 1), "king_square_called_K": round(100 * isk / max(n, 1), 1), "false_pieces_per_frame_af": round(fp / max(len(items), 1), 3)}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--crop", default="canon", choices=["canon", "none"])
    ap.add_argument("--imgsz", type=int, default=800)
    ap.add_argument("--sets", default="chessred_val,fenit,chessq,chessred_test,video_test,kripner")
    ap.add_argument("--repo", default=C.REPO)
    ap.add_argument("--out", default=os.path.expanduser("~/chess180/work/scores"))
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--device", default=None, help="cpu for a smoke test while the GPU is busy")
    a = ap.parse_args()
    from ultralytics import YOLO

    model = YOLO(a.weights)
    pose = model.task == "pose"
    os.makedirs(f"{a.out}/preds", exist_ok=True)
    name = f"{a.tag}__{a.crop}{a.imgsz}"
    report = {"weights": a.weights, "crop": a.crop, "imgsz": a.imgsz, "task": model.task, "thr": THR, "sets": {}}
    for s in a.sets.split(","):
        if s.startswith("rig_"):  # rig_overhead, rig_diagonal: the nov21 rig frames (rig_nov21.py), not part of the pre-registered sets
            import rig_nov21

            items = rig_nov21.items(s[4:])
        else:
            items = C.test_items(s, a.repo)
        if a.limit:
            items = items[: a.limit]
        pk = f"{a.out}/preds/{name}__{s}.pkl"
        if os.path.exists(pk) and not a.limit:
            P = pickle.load(open(pk, "rb"))
        else:
            print(f"[{s}] inference on {len(items)} images", flush=True)
            P = infer(model, items, a.crop, a.imgsz, pose, a.device)
            if not a.limit:
                pickle.dump(P, open(pk, "wb"))
        rep = {}
        for how in (["iou", "base"] if pose else ["iou"]):
            preds = [decode(it, P[it["id"]], how) for it in items]
            rep[how] = kripner(items, preds) if s == "kripner" else summarize(items, preds)
            if s == "kripner":
                rep[how].update({"squares": summarize(items, preds)["squares"]})
        if pose:
            rep["kp"] = kp_error(items, P)
        report["sets"][s] = rep
        for how, r in rep.items():
            if how == "kp":
                print(f"{s:14s} kp    {r}", flush=True)
            elif s == "kripner":
                print(f"{s:14s} {how:5s} K-square occupied {r['king_square_occupied']}%  called K {r['king_square_called_K']}%  false pieces/frame {r['false_pieces_per_frame_af']}   | published: {PUBLISHED[s]}", flush=True)
            else:
                print(f"{s:14s} {how:5s} squares {r['squares']}  pieces {r['pieces']} {r['pieces_ci']}  exact {r['exact']}  modes {r['modes']}   | published (sq/pc/exact): {PUBLISHED.get(s, '-')}", flush=True)
    json.dump(report, open(f"{a.out}/{name}.json", "w"), indent=1)
    print("saved", f"{a.out}/{name}.json")
