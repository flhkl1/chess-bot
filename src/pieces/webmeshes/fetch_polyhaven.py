"""Lighting images (HDRIs) and surface photos for src/pieces/blender_render.py, from Poly Haven (all CC0) through its public API.

  python fetch_polyhaven.py ASSETS_DIR      -> ASSETS_DIR/hdri/<id>_1k.hdr, ASSETS_DIR/tex/<id>_diff_1k.jpg, ASSETS_DIR/polyhaven.json (what was taken)

The renderer reads every file in ASSETS_DIR/hdri as a world light and every file in ASSETS_DIR/tex as a grain / table photo.
Choice: the most downloaded indoor and studio HDRIs (the robot stands indoors), wood for boards and tables, some cloth, concrete and tiles for tables.
Each file is checked against the md5 the API gives.
"""
import hashlib
import json
import os
import sys
import time
import urllib.parse
import urllib.request

API = "https://api.polyhaven.com"
UA = {"User-Agent": "chess-piece-research/0.1 (course project)"}
HDRI = [("indoor", 45), ("studio", 15)]
TEX = [("wood", 45), ("fabric", 10), ("concrete", 8), ("tiles", 6), ("plaster", 4)]
SKIP_WORDS = ("bark", "roof", "moon", "aerial", "ground", "forest", "mud", "sand", "snow", "road", "asphalt", "cobble")


def get(url):
    for k in range(4):
        try:
            return urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=60).read()
        except Exception as e:  # noqa: BLE001
            err = e
            time.sleep(2 + 3 * k)
    raise err


def pick(kind, plan):
    seen, out = set(), []
    for cat, n in plan:
        A = json.loads(get(f"{API}/assets?t={kind}&c={urllib.parse.quote(cat)}"))
        ids = sorted(A, key=lambda i: -A[i].get("download_count", 0))
        k = 0
        for i in ids:
            if k >= n:
                break
            if i in seen or any(w in i for w in SKIP_WORDS) or any(c in ("outdoor", "terrain", "natural") for c in A[i].get("categories", [])) and kind == "textures":
                continue
            seen.add(i)
            out.append({"id": i, "name": A[i].get("name"), "category": cat, "authors": list(A[i].get("authors", {})), "page": f"https://polyhaven.com/a/{i}"})
            k += 1
    return out


def fetch(rec, dst):
    if os.path.exists(dst) and hashlib.md5(open(dst, "rb").read()).hexdigest() == rec["md5"]:
        return "kept"
    data = get(rec["url"])
    if hashlib.md5(data).hexdigest() != rec["md5"]:
        return "MD5 MISMATCH"
    with open(dst, "wb") as fh:
        fh.write(data)
    return "ok"


if __name__ == "__main__":
    root = sys.argv[1]
    os.makedirs(f"{root}/hdri", exist_ok=True)
    os.makedirs(f"{root}/tex", exist_ok=True)
    taken, size, bad = [], 0, 0
    for a in pick("hdris", HDRI):
        rec = json.loads(get(f"{API}/files/{a['id']}"))["hdri"]["1k"]["hdr"]
        r = fetch(rec, f"{root}/hdri/{a['id']}_1k.hdr")
        bad += r not in ("ok", "kept")
        size += rec["size"]
        taken.append(dict(a, kind="hdri", file=f"hdri/{a['id']}_1k.hdr", result=r))
    for a in pick("textures", TEX):
        F = json.loads(get(f"{API}/files/{a['id']}"))
        if "Diffuse" not in F or "1k" not in F["Diffuse"] or "jpg" not in F["Diffuse"]["1k"]:
            continue
        rec = F["Diffuse"]["1k"]["jpg"]
        r = fetch(rec, f"{root}/tex/{a['id']}_diff_1k.jpg")
        bad += r not in ("ok", "kept")
        size += rec["size"]
        taken.append(dict(a, kind="tex", file=f"tex/{a['id']}_diff_1k.jpg", result=r))
    json.dump(taken, open(f"{root}/polyhaven.json", "w"), indent=1)
    print("hdri", sum(t["kind"] == "hdri" for t in taken), "| tex", sum(t["kind"] == "tex" for t in taken), "| MB", round(size / 1e6, 1), "| failed", bad)
    print("tex ids:", " ".join(t["id"] for t in taken if t["kind"] == "tex"))
    print("POLYHAVEN_DONE")
