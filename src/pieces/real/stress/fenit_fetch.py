"""T5: fetch a spread sample of the Fenit dataset (Mendeley wpp9xnbcp6, CC BY 4.0; Harjanto, Oei, Susanto, Binus University) with a generic User-Agent.
Each photo (about 7-10 MB) is downloaded into memory, downscaled to <= 1600 px long side, stored as JPEG q92 in data/pieces/stress/fenit/img/<stem>.jpg (never committed),
and the original is discarded. Labels (.txt, YOLO-pose style) are fetched for all. Selection: every k-th photo in FEN-sorted order, N=150 (spread across positions)."""
import io
import json
import os
import sys
import urllib.request

import numpy as np
from PIL import Image, ImageOps

D = "data/pieces/stress/fenit"
N = int(sys.argv[1]) if len(sys.argv) > 1 else 150
d = json.load(open(f"{D}/ds.json"))
norm = lambda s: s.rsplit(".", 1)[0].replace("-", "_").rsplit(" ", 1)[0]  # noqa: E731
tx = {norm(f): f for f in os.listdir(f"{D}/txt") if f.endswith(".txt")}
imgs = sorted((x for x in d["files"] if not x["filename"].endswith((".txt", ".yaml"))), key=lambda x: x["filename"])
imgs = [x for x in imgs if norm(x["filename"]) in tx and x["filename"].endswith(".jpeg")]  # FEN-named photos only (the timestamp-named .jpg ones carry no FEN)
sel = [imgs[i] for i in np.linspace(0, len(imgs) - 1, N).astype(int)]
os.makedirs(f"{D}/img", exist_ok=True)
meta = {}
for x in sel:
    stem = norm(x["filename"])
    out = f"{D}/img/{stem}.jpg"
    meta[stem] = {"label": tx[stem], "orig": x["filename"]}
    if os.path.exists(out):
        continue
    r = urllib.request.Request(x["content_details"]["download_url"], headers={"User-Agent": "research-client/1.0"})
    im = Image.open(io.BytesIO(urllib.request.urlopen(r, timeout=120).read()))
    im = ImageOps.exif_transpose(im).convert("RGB")
    meta[stem]["orig_size"] = im.size
    s = 1600 / max(im.size)
    if s < 1:
        im = im.resize((round(im.size[0] * s), round(im.size[1] * s)), Image.LANCZOS)
    im.save(out, quality=92)
json.dump(meta, open(f"{D}/selected.json", "w"))
print("fetched", len(os.listdir(f"{D}/img")))
