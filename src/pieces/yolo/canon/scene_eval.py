"""The scene reader (scene.py) on fresh synthetic renders that no model was trained on: exact truth for pose, position and off-board pieces.

  python scene_eval.py --weights W.pt --synth ~/chess180/work/synth/scene_test --out DIR [--split test|dev|all]

Truth pieces counted (as in synth/add_synth.py): not behind the camera, box at least 30% inside the crop the reader uses (margin 0.5),
not covered more than 60% by an occluder. Truth position: the base centre of a standing piece, the middle of the axis of a lying one.
Matching per frame: Hungarian on the board-plane distance between predicted and true positions, gate 0.5 square.
Groups: standing on the board, standing next to it, lying anywhere. Per group: found %, type and colour right %, pose right %,
position error (squares, and mm on a 57 mm board). False pieces = predictions matched to nothing.
Split: frames with an even id are development (thresholds in scene.py may be tuned there), odd ids are the test half.
"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canon as C  # noqa: E402
import scene as S  # noqa: E402

Y = C.Y
TYPES = "PNBRQK"
BOARD = np.array([[-4, -4, 0], [4, -4, 0], [4, 4, 0], [-4, 4, 0]], float)


def truth(rec, img, part, x0, y0, x1, y1):
    H, W = img.shape[:2]
    occ = None
    if rec.get("mask"):
        m = cv2.imread(f"{part}/mask/{rec['id']:06d}.png", cv2.IMREAD_UNCHANGED)
        if m is not None and m.ndim == 3 and m.shape[2] == 4:
            occ = m[..., 3] > 0
    out = []
    for p in rec["pieces"]:
        if p.get("behind"):
            continue
        b = np.array(p["tight"], float)
        cb, lost = Y.clip_box(b - [x0, y0, x0, y0], x1 - x0, y1 - y0)
        if cb[2] - cb[0] < 2 or cb[3] - cb[1] < 2 or lost > 0.7:
            continue
        if occ is not None:
            X0, Y0, X1, Y1 = int(max(b[0], 0)), int(max(b[1], 0)), int(min(np.ceil(b[2]), W)), int(min(np.ceil(b[3]), H))
            if X1 > X0 and Y1 > Y0 and occ[Y0:Y1, X0:X1].mean() > 0.6:
                continue
        bw, tw = np.array(p["base_w"]), np.array(p["top_w"])
        lying = bool(p.get("fallen"))
        pos = ((bw[:2] + tw[:2]) / 2 if lying else bw[:2]) + 4
        on = 0 <= bw[0] + 4 < 8 and 0 <= bw[1] + 4 < 8
        out.append({"cls": TYPES.index(p["t"]) + (6 if p["side"] else 0), "lying": lying, "pos": pos,
                    "group": "lying" if lying else ("standing on the board" if on and not p.get("off") else "standing next to it"),
                    "axis": np.degrees(np.arctan2(*(tw[:2] - bw[:2])[::-1]))})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--synth", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--split", default="test", choices=["test", "dev", "all"])
    ap.add_argument("--device", default=None)
    ap.add_argument("--square-mm", type=float, default=57.0)
    ap.add_argument("--table", default="known", choices=["known", "zero"], help="table height below the board top: the render's own (as measured once on a rig) or 0")
    ap.add_argument("--focal", default="true", choices=["true", "corners"], help="the render's focal length (a calibrated camera) or one estimated from the 4 corners")
    ap.add_argument("--heights", default="none", choices=["none", "known"], help="standing / lying: geometry alone, or tested against the set's known piece heights")
    ap.add_argument("--sheet", type=int, default=8, help="frames drawn for a look")
    a = ap.parse_args()
    from ultralytics import YOLO

    model = YOLO(a.weights)
    os.makedirs(a.out, exist_ok=True)
    G = {}
    false_pieces, frames, drawn = 0, 0, []
    for part in sorted(glob.glob(os.path.join(os.path.expanduser(a.synth), "part*/"))):
        for line in open(f"{part}/labels.jsonl"):
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:  # a render still writing
                continue
            if (a.split == "test" and rec["id"] % 2 == 0) or (a.split == "dev" and rec["id"] % 2 == 1):
                continue
            img = cv2.imread(f"{part}/img/{rec['id']:06d}.jpg")
            if img is None:
                continue
            H, W = img.shape[:2]
            K, R, t = np.array(rec["K"]), np.array(rec["R"]), np.array(rec["t"])
            c = (BOARD @ R.T + t) @ K.T
            corners = c[:, :2] / c[:, 2:3]
            f = float(K[0, 0]) if a.focal == "true" else None
            x0, y0, x1, y1 = C.canon_box(Y.camera(corners, W, H, float(K[0, 0])), W, H, 0.5)
            T = truth(rec, img, part, x0, y0, x1, y1)
            zt = [p["base_w"][2] for p in rec["pieces"] if p.get("off") and not p.get("fallen")]
            table_mm = -float(np.median(zt)) * a.square_mm if (zt and a.table == "known") else 0.0  # on a rig: measured once
            hts = None
            if a.heights == "known":                                    # the set's heights, as measured once for a rig's set
                hts = {}
                for p in rec["pieces"]:
                    if p.get("height"):                                 # the pieces beside the board use the same meshes but carry no height
                        hts.setdefault(p["t"], []).append(p["height"])
                hts = {k: float(np.median(v)) for k, v in hts.items()}
                for k in "PNBRQK":
                    hts.setdefault(k, float(np.median([v for v in hts.values()])))
            P = S.read_scene(model, img, corners, a.square_mm, f=f, device=a.device, table_mm=table_mm, heights=hts)
            frames += 1
            pairs = []
            if T and P:
                D = np.array([[np.hypot(*(np.array(p["board"]) - g["pos"])) for p in P] for g in T])
                ri, ci = linear_sum_assignment(D)
                pairs = [(i, j) for i, j in zip(ri, ci) if D[i, j] <= 0.5]
            hit = {i: j for i, j in pairs}
            false_pieces += len(P) - len(pairs)
            for i, g in enumerate(T):
                s = G.setdefault(g["group"], {"n": 0, "found": 0, "cls": 0, "pose": 0, "err": [], "axis": [], "elev": []})
                s["n"] += 1
                if i not in hit:
                    continue
                p = P[hit[i]]
                s["found"] += 1
                s["cls"] += p["cls"] == g["cls"]
                ok = (p["pose"] == "lying") == g["lying"]
                s["pose"] += ok
                s.setdefault("flag", 0)
                s.setdefault("flag_err", 0)
                s["flag"] += p.get("unsure", False)
                s["flag_err"] += p.get("unsure", False) and not ok
                s["err"].append(float(np.hypot(*(np.array(p["board"]) - g["pos"]))))
                s["elev"].append(rec["elev_deg"])
                if g["lying"] and p["pose"] == "lying":
                    s["axis"].append(abs((p["axis_deg"] - g["axis"] + 180) % 360 - 180))
            if len(drawn) < a.sheet and any(g["lying"] for g in T):
                drawn.append(S.draw(img, corners, P, f=f, side=480))
    rows = {}
    for k, s in G.items():
        e = np.array(s["err"]) if s["err"] else np.array([np.nan])
        rows[k] = {"truth pieces": s["n"], "found %": round(100 * s["found"] / max(s["n"], 1), 1),
                   "type+colour right % (found)": round(100 * s["cls"] / max(s["found"], 1), 1),
                   "pose right % (found)": round(100 * s["pose"] / max(s["found"], 1), 1),
                   "position error median sq": round(float(np.median(e)), 3), "p90 sq": round(float(np.percentile(e, 90)), 3),
                   "median mm @%g" % a.square_mm: round(float(np.median(e)) * a.square_mm, 1),
                   "p90 mm": round(float(np.percentile(e, 90)) * a.square_mm, 1)}
        hi = [x for x, el in zip(s["err"], s["elev"]) if el >= 45]
        if hi:
            rows[k]["median mm, camera >=45 deg"] = round(float(np.median(hi)) * a.square_mm, 1)
        if s.get("flag"):
            rows[k]["flagged unsure % (found)"] = round(100 * s["flag"] / max(s["found"], 1), 1)
            rows[k]["pose errors caught by the flag"] = f'{s["flag_err"]} of {s["found"] - s["pose"]}'
        if s["axis"]:
            rows[k]["axis error median deg"] = round(float(np.median(s["axis"])), 1)
    res = {"split": a.split, "table": a.table, "focal": a.focal, "heights": a.heights, "synth": a.synth, "frames": frames, "false pieces per frame": round(false_pieces / max(frames, 1), 2), "groups": rows,
           "thresholds": {"MISS": S.MISS, "LOW": S.LOW, "Z_BASE": S.Z_BASE, "Z_TOP": S.Z_TOP}}
    print(json.dumps(res, indent=1))
    json.dump(res, open(f"{a.out}/scene_eval_{os.path.basename(os.path.normpath(a.synth))}_{a.split}_{a.table}_{a.focal}_{a.heights}.json", "w"), indent=1)
    if drawn:
        rows_img = [np.hstack(drawn[i:i + 2]) for i in range(0, len(drawn) - 1, 2)]
        cv2.imwrite(f"{a.out}/scene_eval_{os.path.basename(os.path.normpath(a.synth))}_{a.split}_{a.table}_{a.focal}_{a.heights}.jpg", np.vstack(rows_img), [cv2.IMWRITE_JPEG_QUALITY, 88])


if __name__ == "__main__":
    main()
