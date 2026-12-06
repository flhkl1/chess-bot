"""Synthetic renders (render_web.py) -> canonical crops and pose label rows, in the layout build_pose_ds.py writes (images/train, labels/train).

  python add_synth.py --synth ~/chess180/work/synth/v1 --out ~/chess180/work/pose_synth_v1 [--workers 8] [--sheet OUT.jpg --sheet-n 12]

--synth holds part*/ directories (or is itself one): img/<id>.jpg, mask/<id>.png, labels.jsonl. For every rendered frame the crop is canon.canon_box
from the board corners (projected with the render camera), the same crop a real photo gets. Labels are exact, from the mesh: tight box, base centre,
top of the axis. Pieces next to the board are labelled like the pieces on it. A piece is left out when it is behind the camera, when more than 70% of
its box is outside the crop, or when an occluder (arm, hand) covers more than 60% of its box. Half the frames get the usual narrow margin around the
board (canon.MARGIN), the other half a wider one (up to 0.7 of the board's size, as far as the image goes), so the model also sees the table next to
the board. ids are s<frame number>, so they cannot collide with the real t/v ids. Frames converted earlier are skipped.
--sheet draws random converted frames with the label rows as written (ds_audit.tile), to check by eye what the training will read.
"""
import argparse
import glob
import json
import os
import sys
from multiprocessing import Pool

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import canon as C  # noqa: E402

Y = C.Y
TYPES = "PNBRQK"
BOARD = np.array([[-4, -4, 0], [4, -4, 0], [4, 4, 0], [-4, 4, 0]], float)  # outer corners a1, h1, h8, a8 in the renderer's scene (1 unit = 1 square)
A = None


def _init(a):
    global A
    A = a


def work(job):
    part, r = job
    iid = f"s{r['id']:06d}"
    if os.path.exists(f"{A.out}/labels/train/{iid}.txt") and os.path.exists(f"{A.out}/images/train/{iid}.jpg"):
        return {"skipped": 1}
    im = cv2.imread(f"{part}/img/{r['id']:06d}.jpg")
    if im is None:
        return {"missing": 1}
    H, W = im.shape[:2]
    K, R, t = np.array(r["K"]), np.array(r["R"]), np.array(r["t"])
    c = (BOARD @ R.T + t) @ K.T
    c = c[:, :2] / c[:, 2:3]
    rng = np.random.default_rng(7919 + r["id"])
    margin = C.MARGIN if rng.random() < 0.5 else float(rng.uniform(C.MARGIN, 0.7))
    x0, y0, x1, y1 = C.canon_box(Y.camera(c, W, H, float(K[0, 0])), W, H, margin)
    crop = im[y0:y1, x0:x1]
    ch, cw = crop.shape[:2]
    s = min(1.0, A.max_side / max(ch, cw))
    if s < 1:
        crop = cv2.resize(crop, (max(1, round(cw * s)), max(1, round(ch * s))), interpolation=cv2.INTER_AREA)
    occ = None
    if r.get("mask"):
        m = cv2.imread(f"{part}/mask/{r['id']:06d}.png", cv2.IMREAD_UNCHANGED)
        if m is not None and m.ndim == 3 and m.shape[2] == 4 and m.shape[:2] == (H, W):
            occ = m[..., 3] > 0
    st = {"images": 1, "boxes": 0, "outside": 0, "covered": 0, "behind": 0, "fallen": 0, "off_board": 0, "kp_out": 0, "per_class": [0] * 12, "side": max(cw, ch), "elev": r["elev_deg"]}
    lines = []
    for p in r["pieces"]:
        if p.get("behind"):
            st["behind"] += 1
            continue
        b = np.array(p["tight"], float)
        cb, lost = Y.clip_box(b - [x0, y0, x0, y0], cw, ch)
        if cb[2] - cb[0] < 2 or cb[3] - cb[1] < 2 or lost > 0.7:
            st["outside"] += 1
            continue
        if occ is not None:
            X0, Y0, X1, Y1 = int(max(b[0], 0)), int(max(b[1], 0)), int(min(np.ceil(b[2]), W)), int(min(np.ceil(b[3]), H))
            if X1 > X0 and Y1 > Y0 and occ[Y0:Y1, X0:X1].mean() > 0.6:
                st["covered"] += 1
                continue
        cl = TYPES.index(p["t"]) + (6 if p["side"] else 0)
        row = f"{cl} {(cb[0] + cb[2]) / 2 / cw:.6f} {(cb[1] + cb[3]) / 2 / ch:.6f} {(cb[2] - cb[0]) / cw:.6f} {(cb[3] - cb[1]) / ch:.6f}"
        for q in (p["base"], p["top"]):
            u, v = q[0] - x0, q[1] - y0
            if 0 <= u < cw and 0 <= v < ch:
                row += f" {u / cw:.6f} {v / ch:.6f} 2"
            else:
                row += " 0 0 0"
                st["kp_out"] += 1
        lines.append(row)
        st["boxes"] += 1
        st["fallen"] += bool(p.get("fallen"))
        st["off_board"] += bool(p.get("off"))
        st["per_class"][cl] += 1
    cv2.imwrite(f"{A.out}/images/train/{iid}.jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, 92])
    open(f"{A.out}/labels/train/{iid}.txt", "w").write("\n".join(lines) + ("\n" if lines else ""))
    return st


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--synth", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-side", type=int, default=1024)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--sheet", default=None)
    ap.add_argument("--sheet-n", type=int, default=12)
    A = ap.parse_args()
    A.out = os.path.abspath(os.path.expanduser(A.out))
    root = os.path.expanduser(A.synth)
    os.makedirs(f"{A.out}/images/train", exist_ok=True)
    os.makedirs(f"{A.out}/labels/train", exist_ok=True)
    jobs = []
    for part in ([root] if os.path.exists(f"{root}/labels.jsonl") else sorted(glob.glob(f"{root}/part*/"))):
        part = part.rstrip("/")
        if not os.path.exists(f"{part}/labels.jsonl"):
            continue
        for line in open(f"{part}/labels.jsonl"):
            try:
                jobs.append((part, json.loads(line)))
            except json.JSONDecodeError:  # the line being written by a render in progress
                pass
    with Pool(A.workers, initializer=_init, initargs=(A,)) as pool:
        res = pool.map(work, jobs, chunksize=16)
    tot = {k: sum(st.get(k, 0) for st in res) for k in ("images", "skipped", "missing", "boxes", "outside", "covered", "behind", "fallen", "off_board", "kp_out")}
    tot["per_class"] = [int(v) for v in np.sum([st["per_class"] for st in res if "per_class" in st], 0)] if tot["images"] else []
    side = [st["side"] for st in res if "side" in st]
    if side:
        tot["crop_longer_side_px_5_50_95"] = [int(np.percentile(side, q)) for q in (5, 50, 95)]
    tot["total_in_out_dir"] = len(glob.glob(f"{A.out}/labels/train/s*.txt"))
    print(json.dumps(tot), flush=True)
    json.dump(tot, open(f"{A.out}/stats_last_run.json", "w"), indent=1)
    if A.sheet:
        import ds_audit as DA

        elev = {f"s{r['id']:06d}": r["elev_deg"] for _, r in jobs}
        ids = sorted(elev)
        rng = np.random.default_rng(0)
        pick = [ids[i] for i in sorted(rng.choice(len(ids), min(A.sheet_n, len(ids)), replace=False))]
        tiles = [DA.tile(cv2.imread(f"{A.out}/images/train/{i}.jpg"), DA.rows_of(f"{A.out}/labels/train/{i}.txt"), f"synthetic {i}   camera {elev[i]:.0f} deg above the table") for i in pick]
        cv2.imwrite(A.sheet, DA.sheet(tiles), [cv2.IMWRITE_JPEG_QUALITY, 90])
        print("sheet", A.sheet, len(tiles))
