"""Train (or resume) one Ultralytics YOLO11 run on a dataset built by build_pose_ds.py. The same script trains the pose model and a detect model.

  python train_pose.py --data ~/chess180/work/pose_canon/data.yaml --model yolo11s-pose.pt --name pose_canon_v0 [--epochs 40 --imgsz 800 --batch 12]

Resumes runs/<name>/weights/last.pt when it exists (safe to restart after a crash or a reboot).
Optimizer fixed to AdamW lr0 6.25e-4, the values the released yolo11s-pieces-v1 run resolved to (docs/yolo_finetune_prereg.md), so the recipe change is the data
(canonical crop, relit copies), the input size, the keypoints and the three augmentation values below; nothing else.
The submitted model is last.pt after the fixed epoch count (the DINO rule; best.pt is not used).

--recipe v1 (PiecePose v1): strong augmentation. Ultralytics' own: mosaic, mixup 0.15, rotation 25 degrees, scale 0.6, translate 0.15, shear 3,
perspective 0.0005, wider HSV. Plus strong_aug.py on every training image: occluders, shadows, glare, tone, blur, low resolution, noise, JPEG.
The recipe is written to runs/<name>_recipe.txt so that a resumed run installs the same transforms.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

if __name__ == "__main__":  # Python 3.14 starts DataLoader workers with forkserver, which re-imports this file
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--model", default="yolo11s-pose.pt")
    ap.add_argument("--name", required=True)
    ap.add_argument("--project", default=os.path.expanduser("~/chess180/work/runs"))
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--imgsz", type=int, default=800)
    ap.add_argument("--batch", type=int, default=12)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--fraction", type=float, default=1.0)
    ap.add_argument("--lr0", type=float, default=0.000625)
    ap.add_argument("--recipe", default="v0", choices=["v0", "v1"])
    ap.add_argument("--close-mosaic", type=int, default=10)
    ap.add_argument("--plots", action="store_true", help="save train_batch*.jpg (augmented samples with their labels)")
    ap.add_argument("--kpt-sigma", type=float, default=0.0, help="OKS sigma of both keypoints (dataset key kpt_oks_sigmas); 0 = the Ultralytics default 1/nkpt = 0.5")
    a = ap.parse_args()
    from ultralytics import YOLO  # noqa: E402

    AUG = {
        "v0": dict(hsv_h=0.03, hsv_v=0.5, degrees=5.0),  # changed from the defaults 0.015 / 0.4 / 0.0: unseen set colours, dim light, cameras that are not level
        "v1": dict(hsv_h=0.05, hsv_s=0.8, hsv_v=0.6, degrees=25.0, translate=0.15, scale=0.6, shear=3.0, perspective=0.0005, mosaic=1.0, mixup=0.15),
    }
    last = f"{a.project}/{a.name}/weights/last.pt"
    rf = f"{a.project}/{a.name}_recipe.txt"
    if os.path.exists(last) and os.path.exists(rf):
        a.recipe = open(rf).read().strip()
    if a.recipe == "v1":
        import strong_aug

        strong_aug.install()
    t0 = time.time()
    if os.path.exists(last):
        print(f"[train_pose] RESUME {last}", flush=True)
        YOLO(last).train(resume=True)
    else:
        print(f"[train_pose] FRESH {a.name} recipe {a.recipe}", flush=True)
        os.makedirs(a.project, exist_ok=True)
        open(rf, "w").write(a.recipe + "\n")
        data = os.path.expanduser(a.data)
        if a.kpt_sigma > 0:  # the keypoint loss is 1 - exp(-d^2 / (8 sigma^2 area)): 0.5 makes it a weak L2 over the whole box, a smaller value asks for precision
            os.makedirs(a.project, exist_ok=True)
            data2 = f"{a.project}/{a.name}_data.yaml"
            open(data2, "w").write(open(data).read() + f"kpt_oks_sigmas: [{a.kpt_sigma}, {a.kpt_sigma}]\n")
            data = data2
        YOLO(a.model).train(
            data=data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, workers=a.workers, project=a.project, name=a.name, exist_ok=True,
            fraction=a.fraction, cache=False, seed=0, deterministic=False, plots=a.plots, patience=100, save_period=-1,
            optimizer="AdamW", lr0=a.lr0, close_mosaic=a.close_mosaic, **AUG[a.recipe],
        )
    print(f"[train_pose] done in {time.time() - t0:.0f}s", flush=True)
