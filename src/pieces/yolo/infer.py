"""Run the YOLO pose (board) and detect (pieces) models on the images of the requested sets and store the raw outputs (pickle per set), so scoring/decoding is CPU-only and thresholds can be
re-chosen without re-running. cwd = data checkout.
  python infer.py --pose runs/pose_s/weights/best.pt --detect runs/detect_s/weights/best.pt --tag s --sets video_test,chessred_test,...
Output: results WORK/preds/<tag>/<set>.pkl = {id: {W, H, pose: None | {kp (4,2), kpc (4,), box, conf}, det: {xyxy (n,4), cls (n,), conf (n,)}}}   (detections at conf >= 0.05, NMS iou 0.6)."""
import argparse
import os
import pickle
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y

SETS = {
    "video_test": lambda: Y.load_video_items("items_test"),
    "video_val": lambda: Y.load_video_items("items_cls_val"),
    "video_all_yunker": lambda: Y.load_video_all("yunker"),
    "video_all_chessflow": lambda: Y.load_video_all("chessflow"),
    "chessred_test": lambda: Y.load_chessred("test"),
    "chessred_val": lambda: Y.load_chessred("val"),
    "chessred_train": lambda: Y.load_chessred("train"),
    "fenit": Y.load_fenit,
    "chessq": Y.load_chessq,
    "kripner": Y.prepare_kripner,
    "video_train_fit": lambda: _train_fit(),
}


def _train_fit():
    """fit check (trained on): 400 random Yunker + 400 ChessFlow train frames + all samryan18"""
    it = Y.load_video_items("items_cls_train_sam")
    rng = np.random.default_rng(0)
    out = []
    for src, n in (("yunker", 400), ("chessflow", 400), ("samryan", 10**6)):
        c = [x for x in it if x["src"] == src]
        out += [c[i] for i in rng.choice(len(c), min(n, len(c)), replace=False)]
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", required=True)
    ap.add_argument("--detect", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--sets", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=8)
    a = ap.parse_args()
    from ultralytics import YOLO

    pm = YOLO(a.pose)
    dm = None if a.detect == "none" else YOLO(a.detect)
    os.makedirs(f"{Y.WORK}/preds/{a.tag}", exist_ok=True)
    for name in a.sets.split(","):
        items = SETS[name]()
        out, t0 = {}, time.time()
        for k in range(0, len(items), a.batch):
            chunk = items[k : k + a.batch]
            paths = [it["path"] for it in chunk]
            rp = pm.predict(paths, imgsz=a.imgsz, conf=0.01, verbose=False, half=True, max_det=3)
            rd = dm.predict(paths, imgsz=a.imgsz, conf=0.05, iou=0.6, verbose=False, half=True, max_det=150) if dm else [None] * len(chunk)
            for it, p, d in zip(chunk, rp, rd):
                W, H = Image.open(it["path"]).size
                pose = None
                if len(p.boxes):
                    j = int(p.boxes.conf.argmax())
                    pose = {"kp": p.keypoints.xy[j].cpu().numpy(), "kpc": p.keypoints.conf[j].cpu().numpy() if p.keypoints.conf is not None else np.ones(4), "box": p.boxes.xyxy[j].cpu().numpy(), "conf": float(p.boxes.conf[j])}
                out[it["id"]] = {"W": W, "H": H, "pose": pose, "det": {"xyxy": d.boxes.xyxy.cpu().numpy(), "cls": d.boxes.cls.cpu().numpy().astype(int), "conf": d.boxes.conf.cpu().numpy()} if d is not None else {"xyxy": np.zeros((0, 4)), "cls": np.zeros(0, int), "conf": np.zeros(0)}}
            if (k // a.batch) % 50 == 0:
                print(name, k, len(items), f"{time.time() - t0:.0f}s", flush=True)
        pickle.dump(out, open(f"{Y.WORK}/preds/{a.tag}/{name}.pkl", "wb"))
        print("done", name, len(out), f"{time.time() - t0:.0f}s", flush=True)
