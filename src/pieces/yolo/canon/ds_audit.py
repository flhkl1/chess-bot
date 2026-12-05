"""Spot check of a dataset built by build_pose_ds.py: what the model was trained on, drawn, and how it compares with our own cameras.

  python ds_audit.py --ds ~/chess180/work/pose_canon --out DIR [--per 6] [--session DIR] [--seed 0]

DIR/ds_<source>.jpg: random training crops of each source (different videos / photo series where possible), exactly the pixels and the label rows
    the training read: box, axis from the base point to the top point, class letter (upper case = white). Cyan = white side, orange = black side.
DIR/audit.json and the printed table: per source the number of images and of videos / series, camera elevation (90 = straight down), pieces per board,
    piece height in px at the training size; the same numbers for our rig frames (rig_nov21.py) and, with --session, for a recording session.
"""
import argparse
import collections
import glob
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import canon as C  # noqa: E402

Y = C.Y
TW, TH = 620, 470
LETTERS = Y.NAMES[1:]
BINS = [(0, 30), (30, 45), (45, 60), (60, 75), (75, 91)]


def rows_of(txt):
    return [[float(v) for v in ln.split()] for ln in open(txt).read().splitlines() if ln.strip()]


def tile(img, rows, caption):
    h, w = img.shape[:2]
    k = min(TW / w, (TH - 24) / h)
    v = cv2.resize(img, None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC if k > 1 else cv2.INTER_AREA)
    H, W = v.shape[:2]
    for r in rows:
        cl = int(r[0])
        col = (255, 230, 80) if cl < 6 else (40, 140, 255)
        x0, y0, x1, y1 = (r[1] - r[3] / 2) * W, (r[2] - r[4] / 2) * H, (r[1] + r[3] / 2) * W, (r[2] + r[4] / 2) * H
        cv2.rectangle(v, (int(x0), int(y0)), (int(x1), int(y1)), col, 1, cv2.LINE_AA)
        if len(r) >= 11 and r[7] > 0 and r[10] > 0:
            b, t = (int(r[5] * W), int(r[6] * H)), (int(r[8] * W), int(r[9] * H))
            cv2.line(v, b, t, col, 2, cv2.LINE_AA)
            cv2.circle(v, b, 4, col, -1, cv2.LINE_AA)
            cv2.circle(v, t, 2, (255, 255, 255), -1, cv2.LINE_AA)
        org = (int(x0) + 2, max(12, int(y0) - 3))
        cv2.putText(v, LETTERS[cl], org, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(v, LETTERS[cl], org, cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    out = np.full((TH, TW, 3), 255, np.uint8)
    out[24:24 + H, :W] = v
    cv2.putText(out, caption, (5, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1, cv2.LINE_AA)
    return out


def sheet(tiles, cols=3):
    n = (len(tiles) + cols - 1) // cols
    s = np.full((n * TH, cols * TW, 3), 255, np.uint8)
    for i, t in enumerate(tiles):
        s[(i // cols) * TH:(i // cols + 1) * TH, (i % cols) * TW:(i % cols + 1) * TW] = t
    return s


def summary(elev, npieces, hpx, groups, kings=None):
    e = np.array(elev, float)
    d = {"images": len(e), "series": len(set(groups)), "elev_median": round(float(np.median(e)), 1), "elev_p5_p95": [round(float(np.percentile(e, 5)), 1), round(float(np.percentile(e, 95)), 1)],
         "elev_share": {f"{a}-{b}": round(float(((e >= a) & (e < b)).mean()), 3) for a, b in BINS},
         "pieces_median": float(np.median(npieces)), "pieces_p5": float(np.percentile(npieces, 5)), "share_under_6_pieces": round(float((np.array(npieces) < 6).mean()), 3),
         "piece_px_median": round(float(np.median(hpx)), 1) if len(hpx) else None}
    if kings is not None:
        d["share_both_kings"] = round(float(np.mean(kings)), 3)
    return d


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ds", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--repo", default=C.REPO)
    ap.add_argument("--per", type=int, default=6)
    ap.add_argument("--imgsz", type=int, default=800)
    ap.add_argument("--session", default=None)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    ds = os.path.expanduser(a.ds)
    os.makedirs(a.out, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    index = {r["path"]: r for r in json.load(open(f"{ds}/index.json"))["train"]}
    man = {r["path"]: r for r in C.load_manifest("combined_train", a.repo)}
    by = collections.defaultdict(list)
    for p, ix in index.items():
        by[ix["src"]].append(p)
    audit = {}
    for src, paths in sorted(by.items()):
        elev, npc, hpx, groups, kings = [], [], [], [], []
        for p in paths:
            r, ix = man[p], index[p]
            x0, y0, x1, y1 = ix["crop"]
            y = np.asarray(r["labels"])
            # the image size is not stored: the crop is clipped to the image, so the principal point is taken as the middle of what the corners and the crop span
            W, H = r.get("w") or r.get("W"), r.get("h") or r.get("H")
            if not W:
                H, W = cv2.imread(os.path.join(a.repo, "dataset", p)).shape[:2] if len(elev) < 400 or rng.random() < 0.1 else (None, None)
            if W:
                elev.append(Y.view_angles(r["corners"], W, H, r.get("f"))[0])
            npc.append(int((y > 0).sum()))
            kings.append(bool((y == 6).sum() == 1 and (y == 12).sum() == 1))
            groups.append(r.get("group") or os.path.dirname(p))
            k = a.imgsz / max(x1 - x0, y1 - y0)
            rows = rows_of(f"{ds}/labels/train/{ix['id']}.txt") if len(hpx) < 20000 else []
            hpx += [rw[4] * (y1 - y0) * ix["scale"] * k / ix["scale"] for rw in rows]
        audit[src] = summary(elev, npc, hpx, groups, kings)
        print(src, json.dumps(audit[src]), flush=True)
        gs = sorted(set(groups))
        pick, used = [], set()
        for i in rng.permutation(len(paths)):
            if groups[i] in used and len(used) < len(gs):
                continue
            used.add(groups[i])
            pick.append(paths[i])
            if len(pick) == a.per:
                break
        tiles = []
        for p in pick:
            ix = index[p]
            tiles.append(tile(cv2.imread(f"{ds}/images/train/{ix['id']}.jpg"), rows_of(f"{ds}/labels/train/{ix['id']}.txt"), f"{src}  {ix['id']}  {str(man[p].get('group') or '')[:24]}"))
        cv2.imwrite(f"{a.out}/ds_{src}.jpg", sheet(tiles), [cv2.IMWRITE_JPEG_QUALITY, 90])
    import rig_nov21 as RG

    for view in ("overhead", "diagonal"):
        items = RG.items(view)
        elev, npc, hpx = [], [], []
        for it in items:
            H, W = it["image"].shape[:2]
            cam = Y.camera(it["corners"], W, H, it["f"])
            x0, y0, x1, y1 = C.canon_box(cam, W, H)
            elev.append(Y.view_angles(it["corners"], W, H, it["f"])[0])
            npc.append(int((it["y"] > 0).sum()))
            hpx += [(b[3] - b[1]) * a.imgsz / max(x1 - x0, y1 - y0) for _, _, b in Y.board_boxes(cam, np.where(it["y"] > 0, 5, 0))]
        audit[f"our rig nov21 {view}"] = summary(elev, npc, hpx, [it["id"].split("/")[0] for it in items])
        print(f"our rig nov21 {view}", json.dumps(audit[f"our rig nov21 {view}"]), flush=True)
    if a.session:
        sys.path.insert(0, os.path.join(C.REPO, "src", "board"))
        import lattice as L

        files = sorted(glob.glob(f"{a.session}/overhead/*.jpg"))
        elev = []
        for fp in files[::6]:
            img = cv2.imread(fp)
            d = L.find(img)
            if d["ok"]:
                elev.append(Y.view_angles(d["corners"], img.shape[1], img.shape[0], None)[0])
        if elev:
            audit["our rig session overhead"] = {"images": len(elev), "elev_median": round(float(np.median(elev)), 1), "note": "focal length estimated from the corners; pieces not labelled"}
            print("our rig session overhead", json.dumps(audit["our rig session overhead"]), flush=True)
    json.dump(audit, open(f"{a.out}/audit.json", "w"), indent=1)
