"""One Ultralytics YOLO11 detect training run with explicit settings (docs/yolo_finetune_prereg.md). Fresh run by default; --resume continues runs/<name>/weights/last.pt.
Env: PYTHONPATH=<yolo_pkgs> YOLO_AUTOINSTALL=false YOLO_CONFIG_DIR=<private dir>.  The submitted model is last.pt (never best.pt)."""
import argparse
import os
import sys
import time

sys.path.insert(0, "/home/andrew/berkeley/cs180/final_project/yolo_pkgs")
ap = argparse.ArgumentParser()
ap.add_argument("--data", required=True)
ap.add_argument("--weights", required=True)
ap.add_argument("--project", required=True)
ap.add_argument("--name", required=True)
ap.add_argument("--epochs", type=int, required=True)
ap.add_argument("--batch", type=int, default=16)
ap.add_argument("--workers", type=int, default=8)
ap.add_argument("--lr0", type=float, required=True)
ap.add_argument("--lrf", type=float, default=0.01)
ap.add_argument("--warmup-epochs", type=float, default=3.0)
ap.add_argument("--warmup-bias-lr", type=float, default=0.1)
ap.add_argument("--freeze", type=int, default=None)
ap.add_argument("--close-mosaic", type=int, default=10)
ap.add_argument("--fraction", type=float, default=1.0)
ap.add_argument("--no-val", action="store_true")
ap.add_argument("--resume", action="store_true")
a = ap.parse_args()
from ultralytics import YOLO  # noqa: E402

last = f"{a.project}/{a.name}/weights/last.pt"
if a.resume:
    YOLO(last).train(resume=True)
else:
    t0 = time.time()
    YOLO(a.weights).train(data=a.data, epochs=a.epochs, imgsz=640, batch=a.batch, workers=a.workers, project=a.project, name=a.name, exist_ok=True, fraction=a.fraction, cache=False, seed=0, deterministic=False, plots=False,
                          patience=100, save_period=-1, optimizer="AdamW", lr0=a.lr0, lrf=a.lrf, warmup_epochs=a.warmup_epochs, warmup_bias_lr=a.warmup_bias_lr, close_mosaic=a.close_mosaic, val=not a.no_val, freeze=a.freeze)
    print(f"[train_det] total {time.time() - t0:.0f}s", flush=True)
