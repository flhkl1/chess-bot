"""What the training reads: batches of a dataset after ALL of the v1 recipe's augmentation (Ultralytics' mosaic, mixup, rotation, scale,
HSV, flips and strong_aug.py), with the labels as they arrive at the loss. Nothing is trained.

  python preview_aug.py DATA.yaml OUT_PREFIX [--n 3 --batch 12 --imgsz 800]
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("data")
    ap.add_argument("out")
    ap.add_argument("--n", type=int, default=3)
    ap.add_argument("--batch", type=int, default=12)
    ap.add_argument("--imgsz", type=int, default=800)
    a = ap.parse_args()
    import strong_aug
    from ultralytics.cfg import get_cfg
    from ultralytics.data import build_dataloader, build_yolo_dataset
    from ultralytics.data.utils import check_det_dataset
    from ultralytics.utils import DEFAULT_CFG
    from ultralytics.utils.plotting import plot_images

    strong_aug.install()
    cfg = get_cfg(DEFAULT_CFG, dict(task="pose", imgsz=a.imgsz, batch=a.batch, hsv_h=0.05, hsv_s=0.8, hsv_v=0.6, degrees=25.0, translate=0.15, scale=0.6,
                                    shear=3.0, perspective=0.0005, mosaic=1.0, mixup=0.15))
    data = check_det_dataset(a.data)
    ds = build_yolo_dataset(cfg, data["train"], a.batch, data, mode="train", stride=32)
    dl = build_dataloader(ds, a.batch, 0, shuffle=True)
    for i, b in enumerate(dl):
        if i >= a.n:
            break
        plot_images(labels=b, paths=b["im_file"], fname="%s_%d.jpg" % (a.out, i), names=data["names"], max_size=2400).join()
        print("%s_%d.jpg" % (a.out, i))
