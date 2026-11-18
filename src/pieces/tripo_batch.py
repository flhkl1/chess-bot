# ruff: noqa: SIM115
"""Photos -> meshes with TripoSR (run in the TripoSR venv: data/pieces/tripo/venv).

  cd data/pieces/tripo && venv/bin/python ../../../src/pieces/tripo_batch.py ../../../subprojects/piece-recognition/photo_manifest.json ../meshes/tripo
Each manifest entry: {id, file, box [x0,y0,x1,y1] or null, ...}. Crop (+8% margin) -> rembg background removal ->
TripoSR (stabilityai/TripoSR, MIT) -> marching cubes at 192^3 (skimage shim for torchmcubes) -> <out>/<id>.obj + cropped png.
"""

import json
import os
import sys

import numpy as np
import rembg
import torch
from PIL import Image

sys.path.insert(0, os.path.join(os.getcwd(), "repo"))
from tsr.system import TSR
from tsr.utils import remove_background, resize_foreground

manifest, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
model = TSR.from_pretrained("stabilityai/TripoSR", config_name="config.yaml", weight_name="model.ckpt")
model.renderer.set_chunk_size(8192)
model.to("cuda")
sess = rembg.new_session()
for m in json.load(open(manifest)):
    f = os.path.join(out, m["id"] + ".obj")
    if os.path.exists(f):
        continue
    im = Image.open(os.path.join("../../..", m["file"])).convert("RGB")
    if m.get("box"):
        x0, y0, x1, y1 = m["box"]
        mx, my = 0.08 * (x1 - x0), 0.08 * (y1 - y0)
        im = im.crop((max(0, x0 - mx), max(0, y0 - my), min(im.width, x1 + mx), min(im.height, y1 + my)))
    im = remove_background(im, sess)
    im = resize_foreground(im, 0.85)
    a = np.array(im).astype(np.float32) / 255.0
    a = a[:, :, :3] * a[:, :, 3:4] + (1 - a[:, :, 3:4]) * 0.5
    im = Image.fromarray((a * 255).astype(np.uint8))
    im.save(os.path.join(out, m["id"] + "_input.png"))
    with torch.no_grad():
        codes = model([im], device="cuda")
    mesh = model.extract_mesh(codes, False, resolution=192)[0]
    mesh.export(f)
    print(m["id"], len(mesh.faces), flush=True)
