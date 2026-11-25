"""Detect-only inference (same settings as infer.py and percep-model's yolo_human45.py: conf>=0.05, NMS iou 0.6, imgsz 640, half, max_det 150) on the eval sets, plus the human-45 boards.
Output WORK/preds/<tag>/<set>.pkl = {id: {W,H,pose:None,det:{xyxy,cls,conf}}} (score_sets.py / score_kripner.py read it; pose-based variants are skipped).
  python infer_det.py --detect weights.pt --tag T --sets human45,fenit,chessq,kripner,video_test,chessred_test --h45-items items_h45_split.json    (cwd = data checkout, read only)"""
import argparse
import json
import os
import pickle
import sys
import time

sys.path.insert(0, "/home/andrew/berkeley/cs180/final_project/yolo_pkgs")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from PIL import Image

import ycommon as Y
import importlib.util

_sp = importlib.util.spec_from_file_location('yolo_infer', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'infer.py'))
_m = importlib.util.module_from_spec(_sp)
_sp.loader.exec_module(_m)
SETS = _m.SETS

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--detect", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--sets", required=True)
    ap.add_argument("--h45-items", default=None)
    ap.add_argument("--batch", type=int, default=8)
    a = ap.parse_args()
    from ultralytics import YOLO

    dm = YOLO(a.detect)
    os.makedirs(f"{Y.WORK}/preds/{a.tag}", exist_ok=True)
    for name in a.sets.split(","):
        items = json.load(open(a.h45_items)) if name == "human45" else SETS[name]()
        out, t0 = {}, time.time()
        bs = 1 if name == "human45" else a.batch  # human45: one image per call exactly like percep-model's yolo_human45.py; other sets: batch 8 like the published infer.py runs
        for k in range(0, len(items), bs):
            chunk = items[k : k + bs]
            rd = dm.predict([it["path"] for it in chunk], imgsz=640, conf=0.05, iou=0.6, verbose=False, half=True, max_det=150)
            for it, d in zip(chunk, rd):
                W, H = Image.open(it["path"]).size
                out[it["id"]] = {"W": W, "H": H, "pose": None, "det": {"xyxy": d.boxes.xyxy.cpu().numpy(), "cls": d.boxes.cls.cpu().numpy().astype(int), "conf": d.boxes.conf.cpu().numpy()}}
        pickle.dump(out, open(f"{Y.WORK}/preds/{a.tag}/{name}.pkl", "wb"))
        print("done", name, len(out), f"{time.time() - t0:.0f}s", flush=True)
