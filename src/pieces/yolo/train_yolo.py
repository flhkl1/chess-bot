"""One YOLO11 training run, resumable.  python train_yolo.py --kind pose|detect --model yolo11s-pose --name pose_s [--epochs 40 --imgsz 640 --batch 16 --fraction 1.0]
Resumes from runs/<name>/weights/last.pt when it exists. Touches a heartbeat file at every train/val batch end and epoch end (the watchdog uses it as liveness signal).
Pose: fliplr=0 (see RESULTS.md). Env expected: PYTHONPATH=<yolo_pkgs> YOLO_AUTOINSTALL=false YOLO_CONFIG_DIR=<private dir>."""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y

ap = argparse.ArgumentParser()
ap.add_argument("--kind", required=True, choices=["pose", "detect"])
ap.add_argument("--model", required=True)
ap.add_argument("--name", required=True)
ap.add_argument("--epochs", type=int, default=40)
ap.add_argument("--imgsz", type=int, default=640)
ap.add_argument("--batch", type=int, default=16)
ap.add_argument("--workers", type=int, default=4)
ap.add_argument("--fraction", type=float, default=1.0)
ap.add_argument("--heartbeat", default=None)
ap.add_argument("--data", default=None, help="yaml name under WORK (default <kind>.yaml)")
ap.add_argument("--extra", nargs="*", default=[], help="key=value Ultralytics overrides")
a = ap.parse_args()
from ultralytics import YOLO  # noqa: E402

RUNS = f"{Y.WORK}/runs"
hb = a.heartbeat or f"{RUNS}/{a.name}.heartbeat"
os.makedirs(RUNS, exist_ok=True)


def beat(trainer=None):
    with open(hb, "w") as f:
        f.write(str(time.time()))


last = f"{RUNS}/{a.name}/weights/last.pt"
resume = os.path.exists(last)
model = YOLO(last if resume else f"{Y.WEIGHTS}/{a.model}.pt")
for ev in ("on_pretrain_routine_end", "on_train_epoch_start", "on_train_batch_end", "on_val_batch_end", "on_fit_epoch_end"):
    model.add_callback(ev, beat)
beat()
print(f"[train_yolo] {'RESUME' if resume else 'FRESH'} {a.name}", flush=True)
if resume:
    model.train(resume=True)
else:
    extra = {"fliplr": 0.0} if a.kind == "pose" else {}
    extra.update({k: float(v) if v.replace(".", "", 1).isdigit() else v for k, v in (e.split("=") for e in a.extra)})
    model.train(data=f"{Y.WORK}/{a.data or a.kind + '.yaml'}", epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, workers=a.workers, project=RUNS, name=a.name, exist_ok=True, fraction=a.fraction, cache=False,
                seed=0, deterministic=False, plots=False, patience=100, save_period=-1, **extra)
