"""Contact sheets of piece candidates (plain shaded side views, no GPU): one tile per shape, labelled with its running number, type and tier.

  python -I sheet.py ROOT OUT_DIR [FILTER]      FILTER: typed | open | all (default typed)

Writes OUT_DIR/sheet_XX.jpg and OUT_DIR/tiles.json (running number -> uid, k, type, tier). The view is orthographic, 15 degrees above the horizon.
"""
import json
import os
import sys

import cv2
import numpy as np
import trimesh

TW, TH, COLS, ROWS = 116, 178, 16, 6


def thumb(v, f, W=TW, H=TH - 22, n=45000, az=35.0, el=15.0):
    img = np.full((H, W), 255, np.uint8)
    try:
        m = trimesh.Trimesh(v, f, process=False)
        p, fi = trimesh.sample.sample_surface(m, n, seed=0)
        nr = m.face_normals[fi]
    except Exception:  # noqa: BLE001
        return img
    a, e = np.radians(az), np.radians(el)
    right = np.array([np.cos(a), np.sin(a), 0.0])
    fwd = np.array([-np.sin(a) * np.cos(e), np.cos(a) * np.cos(e), -np.sin(e)])
    up = np.cross(right, fwd)
    x, y, d = p @ right, -(p @ up), p @ fwd
    s = min((W - 8) / max(np.ptp(x), 1e-9), (H - 8) / max(np.ptp(y), 1e-9))
    u = np.clip(np.round((x - 0.5 * (x.min() + x.max())) * s + W / 2).astype(int), 0, W - 1)
    w = np.clip(np.round((y - 0.5 * (y.min() + y.max())) * s + H / 2).astype(int), 0, H - 1)
    light = -fwd + 0.7 * up - 0.6 * right
    light /= np.linalg.norm(light)
    val = (40 + 190 * np.abs(nr @ light)).astype(np.uint8)
    pix = w * W + u
    o = np.lexsort((d, pix))
    ps = pix[o]
    first = np.r_[True, ps[1:] != ps[:-1]]
    img.flat[ps[first]] = val[o][first]
    return img


if __name__ == "__main__":
    root, out = sys.argv[1], sys.argv[2]
    flt = sys.argv[3] if len(sys.argv) > 3 else "typed"
    os.makedirs(out, exist_ok=True)
    recs = json.load(open(f"{root}/cand_typed.json" if os.path.exists(f"{root}/cand_typed.json") else f"{root}/cand.json"))
    items = []
    for r in recs:
        for g in r["groups"]:
            if flt == "all" or (flt == "typed") == bool(g["type"]):
                items.append((r, g))
    order = "KQRBNP"
    if flt == "typed":
        items.sort(key=lambda it: (order.index(it[1]["type"]), it[0]["uid"], it[1]["k"]))
    tiles, per = [], COLS * ROWS
    for s0 in range(0, len(items), per):
        sheet = np.full((ROWS * TH, COLS * TW, 3), 255, np.uint8)
        for n, (r, g) in enumerate(items[s0:s0 + per]):
            z = np.load(f"{root}/cand/{r['uid']}.npz")
            t = cv2.cvtColor(thumb(z[f"v_{g['k']}"].astype(float), z[f"f_{g['k']}"]), cv2.COLOR_GRAY2BGR)
            y0, x0 = (n // COLS) * TH, (n % COLS) * TW
            sheet[y0 + 22:y0 + TH, x0:x0 + TW] = t
            num = s0 + n
            cv2.putText(sheet, f"{num} {g['type'] or '?'}{g['tier']} x{g['count']}", (x0 + 3, y0 + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, {"A": (0, 110, 0), "B": (160, 90, 0)}.get(g["tier"], (0, 0, 200)), 1, cv2.LINE_AA)
            cv2.rectangle(sheet, (x0, y0), (x0 + TW - 1, y0 + TH - 1), (225, 225, 225), 1)
            tiles.append({"n": num, "uid": r["uid"], "k": g["k"], "type": g["type"], "tier": g["tier"], "name": r["name"][:60], "faces": g["faces"], "asym": g["asym"]})
        cv2.imwrite(f"{out}/sheet_{s0 // per:02d}.jpg", sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])
    json.dump(tiles, open(f"{out}/tiles.json", "w"))
    print("tiles", len(tiles), "| sheets", (len(items) + per - 1) // per)
    print("SHEET_DONE")
