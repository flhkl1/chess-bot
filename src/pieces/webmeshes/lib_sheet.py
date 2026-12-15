"""Overview of the finished piece libraries: one block per source model that has all six piece types, pieces in the order K Q R B N P.

  python -I lib_sheet.py OUT.jpg LIB_DIR [LIB_DIR ...]

Also writes OUT.json (block number -> library, set, mesh ids) and prints the totals over the libraries. Plain shaded side views (orthographic, 15 degrees above the horizon), no GPU.
"""
import collections
import json
import os
import sys

import cv2
import numpy as np
import trimesh

TW, TH, PER_ROW, GAP, CAP = 84, 124, 3, 22, 18


def read_obj(path):
    v, f = [], []
    for line in open(path):
        if line.startswith("v "):
            v.append([float(x) for x in line.split()[1:4]])
        elif line.startswith("f "):
            f.append([int(t.split("/")[0]) - 1 for t in line.split()[1:4]])
    return np.array(v), np.array(f)


def thumb(v, f, W=TW, H=TH, n=30000, az=35.0, el=15.0):
    img = np.full((H, W), 255, np.uint8)
    m = trimesh.Trimesh(v, f, process=False)
    p, fi = trimesh.sample.sample_surface(m, n, seed=0)
    nr = m.face_normals[fi]
    a, e = np.radians(az), np.radians(el)
    right = np.array([np.cos(a), np.sin(a), 0.0])
    fwd = np.array([-np.sin(a) * np.cos(e), np.cos(a) * np.cos(e), -np.sin(e)])
    up = np.cross(right, fwd)
    x, y, d = p @ right, -(p @ up), p @ fwd
    s = (H - 8) / 1.12  # one scale for all pieces: height 1 fills the tile, so widths compare across pieces
    u = np.clip(np.round(x * s + W / 2).astype(int), 0, W - 1)
    w = np.clip(np.round((y - y.max()) * s + H - 4).astype(int), 0, H - 1)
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
    out, libs = sys.argv[1], sys.argv[2:]
    entries = []
    for d in libs:
        for e in json.load(open(os.path.join(d, "index.json"))):
            entries.append(dict(e, dir=d))
    sets = collections.defaultdict(dict)
    for e in entries:
        sets[(e["dir"], e["set"])].setdefault(e["type"], e)
    full = [(k, s) for k, s in sets.items() if len(s) == 6]
    full.sort(key=lambda ks: (0 if ks[1]["K"].get("style") in (None, "staunton") else 1, -min(e["n_faces"] for e in ks[1].values())))
    bw = 6 * TW + GAP
    rows = (len(full) + PER_ROW - 1) // PER_ROW
    sheet = np.full((rows * (TH + CAP) + 8, PER_ROW * bw, 3), 255, np.uint8)
    for n, (key, s) in enumerate(full):
        x0, y0 = (n % PER_ROW) * bw + GAP // 2, (n // PER_ROW) * (TH + CAP) + 4
        for i, t in enumerate("KQRBNP"):
            e = s[t]
            v, f = read_obj(os.path.join(e["dir"], e["file"]))
            sheet[y0 + CAP:y0 + CAP + TH, x0 + i * TW:x0 + (i + 1) * TW] = cv2.cvtColor(thumb(v, f), cv2.COLOR_GRAY2BGR)
        cv2.putText(sheet, f"{n + 1}  {str(s['K']['author'])[:38]}", (x0 + 2, y0 + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (110, 110, 110), 1, cv2.LINE_AA)
    cv2.imwrite(out, sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])
    json.dump([{"n": n + 1, "lib": key[0], "set": key[1], "author": s["K"]["author"], "ids": {t: s[t]["id"] for t in "KQRBNP"}, "tiers": "".join(s[t]["tier"] for t in "KQRBNP")} for n, (key, s) in enumerate(full)],
              open(os.path.splitext(out)[0] + ".json", "w"), indent=1)
    print("libraries", len(libs), "| meshes", len(entries), "| by type", dict(collections.Counter(e["type"] for e in entries)))
    print("source models", len(sets), "| with all six types", len(full), "| with 3-5 types", sum(3 <= len(s) < 6 for s in sets.values()), "| with 1-2 types", sum(len(s) < 3 for s in sets.values()))
    print("authors", len({e["author"] for e in entries}), "| licences", dict(collections.Counter(e["license"] for e in entries)), "| styles", dict(collections.Counter(e.get("style") for e in entries)))
    print("faces median", int(np.median([e["n_faces"] for e in entries])), "| max", max(e["n_faces"] for e in entries), "| wrote", out, sheet.shape)
