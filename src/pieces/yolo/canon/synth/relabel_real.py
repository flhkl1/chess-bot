"""Stage 2 of PiecePose v1: give the real training photos exact geometry.

The real set's only ground truth is which piece stands on which square (the FEN) and the board corners. Its boxes and its two keypoints were
computed by a rule (square centre, one fixed height per type, a camera estimated from the corners) and are visibly off the pieces. Here a model
trained on synthetic images only (exact labels) reads each real crop, and its detections are matched to the occupied squares: the class comes
from the FEN, the box and the two keypoints from the model.

  python relabel_real.py --weights runs/pose_v1_sim/weights/last.pt --ds ~/chess180/work/pose_canon --out ~/chess180/work/pose_real_v1 [--cap 10] [--sheet OUT.jpg]

Matching, per image (Hungarian): a detection may take a square when its base point lies within 0.75 square of the square's centre and its box
overlaps the rule box (IoU >= 0.15). Cost = that distance, + 0.25 when the model read another type or side. Detections on empty squares are
dropped: the FEN says nothing stands there. Detections next to the board (base point more than 0.25 square outside the 64 squares) have no
truth to check them against. The sure ones (confidence >= --off-conf) are kept with the model's own class: the synthetic set labels such
pieces, and a real photo that left them out would teach the opposite. The unsure ones (from --conf up to --off-conf: about half are pieces in
a heap of captured ones, the rest clock faces, sleeves, print) are smeared out of the image, so that they count neither as a piece nor as
background; the image is then written as a new file instead of a link. Squares left without a detection keep their rule row when they are at most 20% of the pieces
(at most one piece on boards with fewer than 5); otherwise the image is left out, because the model does not read it well enough to relabel it.
--cap N keeps at most N frames per video (the videos give about 20 near-identical frames each); photo sources are kept whole.
Out: images/train/<id>.jpg (links to the crops of --ds), labels/train/<id>.txt, relabel.json (counts per source, and how often the model's own
class agreed with the FEN on the matched pieces: its accuracy on real photos it never trained on), off_board.json (the rows kept next to the board).
"""
import argparse
import collections
import json
import os
import sys

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import canon as C  # noqa: E402

Y = C.Y
BIG = 1e6


def smear(img, boxes, keep):
    """Blur the boxes beyond recognition, except where a kept label's box lies."""
    h, w = img.shape[:2]
    out = img.copy()
    hold = np.zeros((h, w), np.uint8)
    for b in keep:
        hold[max(int(b[1]), 0):int(b[3]) + 1, max(int(b[0]), 0):int(b[2]) + 1] = 1
    for b in boxes:
        bw, bh = b[2] - b[0], b[3] - b[1]
        pad = int(0.15 * max(bw, bh)) + 3
        x0, y0, x1, y1 = max(int(b[0]) - pad, 0), max(int(b[1]) - pad, 0), min(int(b[2]) + pad + 1, w), min(int(b[3]) + pad + 1, h)
        if x1 - x0 < 3 or y1 - y0 < 3:
            continue
        sg = max(5.0, 0.45 * max(bw, bh))
        X0, Y0, X1, Y1 = max(x0 - int(2 * sg), 0), max(y0 - int(2 * sg), 0), min(x1 + int(2 * sg), w), min(y1 + int(2 * sg), h)
        blur = cv2.GaussianBlur(img[Y0:Y1, X0:X1], (0, 0), sg)[y0 - Y0:y1 - Y0, x0 - X0:x1 - X0]
        a = np.zeros((y1 - y0, x1 - x0), np.float32)
        a[pad // 2:a.shape[0] - pad // 2, pad // 2:a.shape[1] - pad // 2] = 1
        a = cv2.GaussianBlur(a, (0, 0), max(pad / 3, 1)) * (1 - hold[y0:y1, x0:x1])
        out[y0:y1, x0:x1] = (out[y0:y1, x0:x1] * (1 - a[..., None]) + blur * a[..., None]).astype(np.uint8)
    return out


def row(cl, box, kps, cw, ch):
    b, _ = Y.clip_box(np.asarray(box, float), cw, ch)
    if b[2] - b[0] < 2 or b[3] - b[1] < 2:
        return None
    s = f"{cl} {(b[0] + b[2]) / 2 / cw:.6f} {(b[1] + b[3]) / 2 / ch:.6f} {(b[2] - b[0]) / cw:.6f} {(b[3] - b[1]) / ch:.6f}"
    for u, v in kps:
        s += f" {u / cw:.6f} {v / ch:.6f} 2" if 0 <= u < cw and 0 <= v < ch else " 0 0 0"
    return s


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--ds", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--repo", default=C.REPO)
    ap.add_argument("--cap", type=int, default=0)
    ap.add_argument("--conf", type=float, default=0.10)
    ap.add_argument("--off-conf", type=float, default=0.7)
    ap.add_argument("--imgsz", type=int, default=800)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--sheet", default=None)
    ap.add_argument("--device", default=None)
    a = ap.parse_args()
    ds, out = os.path.abspath(os.path.expanduser(a.ds)), os.path.abspath(os.path.expanduser(a.out))
    os.makedirs(f"{out}/images/train", exist_ok=True)
    os.makedirs(f"{out}/labels/train", exist_ok=True)
    man = {r["path"]: r for r in C.load_manifest("combined_train", a.repo)}
    index = json.load(open(f"{ds}/index.json"))["train"]
    rng = np.random.default_rng(0)
    if a.cap:  # videos only: the photo sources (chessred2k, samryan18) hold a different position in every image
        groups, photos = collections.defaultdict(list), []
        for ix in index:
            if ix["path"].startswith("images/video/"):
                groups[man[ix["path"]].get("group") or os.path.dirname(ix["path"])].append(ix)
            else:
                photos.append(ix)
        index = photos + [g[i] for _, g in sorted(groups.items()) for i in sorted(rng.choice(len(g), min(a.cap, len(g)), replace=False))]
    if a.limit:
        index = [index[i] for i in sorted(rng.choice(len(index), min(a.limit, len(index)), replace=False))]
    from ultralytics import YOLO

    model = YOLO(a.weights)
    S = collections.defaultdict(lambda: collections.Counter())
    kept, OFF = [], []  # OFF: the rows kept next to the board [id, confidence, class, x0, y0, x1, y1 in crop px], for a look at what they are
    for n, ix in enumerate(index):
        r = man[ix["path"]]
        crop = cv2.imread(f"{ds}/images/train/{ix['id']}.jpg")
        ch, cw = crop.shape[:2]
        x0, y0, x1, y1 = ix["crop"]
        sc = ix["scale"]
        W, H = r.get("W"), r.get("H")
        if not W:
            H, W = cv2.imread(os.path.join(a.repo, "dataset", r["path"])).shape[:2]
        corners, y = np.asarray(r["corners"], float), np.asarray(r["labels"], int)
        cam = Y.camera(corners, W, H, r.get("f"))
        to_crop = lambda p: (np.asarray(p, float) - [x0, y0]) * sc  # noqa: E731
        rule = []  # (square, class 1..12, box in crop px, keypoints in crop px)
        for sq, cl, b in Y.board_boxes(cam, y):
            kp, _ = C.piece_kpts(cam, sq % 8, sq // 8, (cl - 1) % 6 + 1)
            rule.append((sq, cl, np.r_[to_crop(b[:2]), to_crop(b[2:])], to_crop(kp)))
        res = model.predict(crop, imgsz=a.imgsz, conf=a.conf, iou=0.6, verbose=False, max_det=150, device=a.device)[0]
        st = S[ix["src"]]
        st["images"] += 1
        st["pieces"] += len(rule)
        nd = len(res.boxes)
        match = {}
        if nd and rule and res.keypoints is not None:
            box = res.boxes.xyxy.cpu().numpy()
            cls = res.boxes.cls.cpu().numpy().astype(int)
            kp = res.keypoints.data.cpu().numpy()[..., :2]
            B = C.to_board(C.img_to_board(to_crop(corners)), kp[:, 0])
            cost = np.full((len(rule), nd), BIG)
            for i, (sq, cl, rb, _) in enumerate(rule):
                d = np.hypot(B[:, 0] - (sq % 8 + 0.5), B[:, 1] - (sq // 8 + 0.5))
                iou = Y.iou_mat(rb[None], box)[0]
                ok = (d < 0.75) & (iou >= 0.15)
                cost[i, ok] = d[ok] + 0.25 * (cls[ok] != cl - 1)
            ri, ci = linear_sum_assignment(cost)
            match = {int(i): int(j) for i, j in zip(ri, ci) if cost[i, j] < BIG / 2}
        missing = len(rule) - len(match)
        st["matched"] += len(match)
        st["class_agrees"] += sum(int(cls[j] == rule[i][1] - 1) for i, j in match.items())
        st["type_agrees"] += sum(int(cls[j] % 6 == (rule[i][1] - 1) % 6) for i, j in match.items())
        if missing > (1 if len(rule) < 5 else 0.2 * len(rule)):
            st["images_left_out"] += 1
            continue
        lines = []
        for i, (sq, cl, rb, rk) in enumerate(rule):
            ln = row(cl - 1, box[match[i]], kp[match[i]], cw, ch) if i in match else row(cl - 1, rb, rk, cw, ch)
            if ln:
                lines.append(ln)
        st["rule_rows_kept"] += missing
        erase, held = [], [box[j] for j in match.values()] + [rb for i, (sq, cl, rb, rk) in enumerate(rule) if i not in match]
        if nd and res.keypoints is not None:
            Ball = C.to_board(C.img_to_board(to_crop(corners)), res.keypoints.data.cpu().numpy()[:, 0, :2])
            cf_all, used = res.boxes.conf.cpu().numpy(), set(match.values())
            for j in range(nd):
                X, Yb = Ball[j]
                if j in used or not (X < -0.25 or X > 8.25 or Yb < -0.25 or Yb > 8.25):
                    continue
                bj = res.boxes.xyxy[j].cpu().numpy()
                ln = row(int(res.boxes.cls[j]), bj, res.keypoints.data[j].cpu().numpy()[:, :2], cw, ch) if cf_all[j] >= a.off_conf else None
                if ln:
                    lines.append(ln)
                    held.append(bj)
                    st["off_board_rows"] += 1
                    OFF.append([ix["id"], round(float(cf_all[j]), 3), int(res.boxes.cls[j])] + [round(float(v), 1) for v in bj])
                else:
                    erase.append(bj)
                    st["off_board_smeared"] += 1
        open(f"{out}/labels/train/{ix['id']}.txt", "w").write("\n".join(lines) + ("\n" if lines else ""))
        link = f"{out}/images/train/{ix['id']}.jpg"
        if os.path.lexists(link):
            os.remove(link)
        if erase:
            cv2.imwrite(link, smear(crop, erase, held), [cv2.IMWRITE_JPEG_QUALITY, 95])
            st["images_smeared"] += 1
        else:
            os.symlink(f"{ds}/images/train/{ix['id']}.jpg", link)
        kept.append(ix["id"])
        if n % 500 == 0:
            print(f"  {n}/{len(index)}", flush=True)
    rep = {}
    for src, st in sorted(S.items()):
        rep[src] = dict(st, matched_share=round(st["matched"] / max(st["pieces"], 1), 4), class_agrees_share=round(st["class_agrees"] / max(st["matched"], 1), 4),
                        type_agrees_share=round(st["type_agrees"] / max(st["matched"], 1), 4))
        print(src, json.dumps(rep[src]), flush=True)
    rep["_total"] = {"images_in": len(index), "images_out": len(kept), "weights": a.weights, "cap": a.cap}
    print(json.dumps(rep["_total"]))
    json.dump(rep, open(f"{out}/relabel.json", "w"), indent=1)
    json.dump(OFF, open(f"{out}/off_board.json", "w"))
    if a.sheet and kept:
        import ds_audit as DA

        pick = [kept[i] for i in sorted(rng.choice(len(kept), min(12, len(kept)), replace=False))]
        tiles = [DA.tile(cv2.imread(f"{out}/images/train/{i}.jpg"), DA.rows_of(f"{out}/labels/train/{i}.txt"), f"real, relabelled  {i}") for i in pick]
        cv2.imwrite(a.sheet, DA.sheet(tiles), [cv2.IMWRITE_JPEG_QUALITY, 90])
        print("sheet", a.sheet)
