# ruff: noqa: SIM115
"""Speed / deployability on this laptop (shared GPU, clocks cannot be fixed without root: reported as is, median and p90 over >= 100 runs after warm-up).
YOLO pose and detect (batch 1, end-to-end predict() incl. letterbox + NMS; fp16 GPU and fp32 CPU), the decoder, and the ViT-S pipeline (multi-scale BoardNet + lattice refinement + rectify + ViT-S upright).
  python bench_speed.py --pose P.pt --detect D.pt [--sizes 640,960] --out results/pieces/yolo/speed.json     (cwd = data checkout; run through dibs with --vram and --cpus 4)"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ycommon as Y


def timeit(fn, n, warm=10, sync=True):
    for _ in range(warm):
        fn()
    ts = []
    for _ in range(n):
        if sync and torch.cuda.is_available():
            torch.cuda.synchronize()
        t = time.perf_counter()
        fn()
        if sync and torch.cuda.is_available():
            torch.cuda.synchronize()
        ts.append((time.perf_counter() - t) * 1000)
    ts = np.array(ts)
    return {"ms_median": round(float(np.median(ts)), 2), "ms_p90": round(float(np.percentile(ts, 90)), 2), "fps": round(1000 / float(np.median(ts)), 1), "runs": n}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", required=True)
    ap.add_argument("--detect", required=True)
    ap.add_argument("--sizes", default="640")
    ap.add_argument("--out", required=True)
    ap.add_argument("--vit", default="results/pieces/multiset/cls/vits_upright/squares.pt")
    ap.add_argument("--board", default="results/pieces/multiset/board_r2/board_last.pt")
    ap.add_argument("--threads", type=int, default=4)
    a = ap.parse_args()
    torch.set_num_threads(a.threads)
    from ultralytics import YOLO

    items = Y.load_video_items("items_test")
    rng = np.random.default_rng(0)
    sel = [items[i] for i in rng.choice(len(items), 100, replace=False)]
    imgs = [cv2.imread(it["path"]) for it in sel]
    big = cv2.imread("data/pieces/stress/fenit/img/" + sorted(os.listdir("data/pieces/stress/fenit/img"))[0])  # a 12-MP phone photo for the resize cost
    res = {"note": f"torch {torch.__version__}, GPU {torch.cuda.get_device_name(0)}, shared with other jobs, {a.threads} CPU threads; 100 distinct held-out video frames (median 640x270 crops) cycled; clocks not fixed", "big_image_hw": list(big.shape[:2])}
    models = {"pose": a.pose, "detect": a.detect}
    for name, w in models.items():
        m = YOLO(w)
        npar = sum(p.numel() for p in m.model.parameters())
        res[name] = {"params_M": round(npar / 1e6, 2), "disk_MB": round(os.path.getsize(w) / 1e6, 1)}
        for sz in map(int, a.sizes.split(",")):
            k = [0]

            def run(dev, half, imgs=imgs, m=m, sz=sz, k=k):
                def f():
                    k[0] += 1
                    m.predict(imgs[k[0] % len(imgs)], imgsz=sz, conf=0.05, verbose=False, half=half, device=dev)

                return f

            torch.cuda.reset_peak_memory_stats()
            res[name][f"gpu_fp16_{sz}"] = timeit(run(0, True), 100)
            res[name][f"gpu_fp16_{sz}"]["peak_vram_MB"] = round(torch.cuda.max_memory_allocated() / 1e6)
            res[name][f"gpu_fp32_{sz}"] = timeit(run(0, False), 100)
            res[name][f"cpu_fp32_{sz}"] = timeit(run("cpu", False), 30, warm=3, sync=False)
            big_f = lambda: m.predict(big, imgsz=sz, conf=0.05, verbose=False, half=True, device=0)  # noqa: E731
            res[name][f"gpu_fp16_{sz}_12MP_photo"] = timeit(big_f, 30, warm=3)
        del m
        torch.cuda.empty_cache()
        print(name, json.dumps(res[name]), flush=True)
    # decoder on CPU
    it = sel[0]
    cam0 = Y.camera(it["corners"], imgs[0].shape[1], imgs[0].shape[0], it.get("f"))
    bx = np.array([b for _, _, b in Y.board_boxes(cam0, it["y"])])
    cl = np.array([c - 1 for _, c, _ in Y.board_boxes(cam0, it["y"])])
    wh = (imgs[0].shape[1], imgs[0].shape[0])
    res["decoder_cpu"] = timeit(lambda: Y.decode(Y.camera(it["corners"], *wh, it.get("f")), wh, bx, cl, np.ones(len(cl))), 100, sync=False)
    res["pipeline_yolo_gpu_fp16_ms_median"] = round(res["pose"]["gpu_fp16_" + a.sizes.split(",")[0]]["ms_median"] + res["detect"]["gpu_fp16_" + a.sizes.split(",")[0]]["ms_median"] + res["decoder_cpu"]["ms_median"], 2)
    res["pipeline_yolo_cpu_ms_median"] = round(res["pose"]["cpu_fp32_" + a.sizes.split(",")[0]]["ms_median"] + res["detect"]["cpu_fp32_" + a.sizes.split(",")[0]]["ms_median"] + res["decoder_cpu"]["ms_median"], 2)
    # ViT-S pipeline: BoardNet multi-scale + refine, rectify + ViT-S
    from crop_models import make_net
    from data import canonical_quad, warp_canvas
    from models import BoardNet
    from multiscale_detect import best
    from pose import focal_elev, nadir_canvas

    bn = BoardNet().cuda().eval()
    bn.load_state_dict(torch.load(a.board))
    net = make_net("dinos-ft-upright").cuda().eval()
    net.load_state_dict(torch.load(a.vit))
    corners_cache = {}
    k = [0]

    def board_stage():
        i = k[0] % 40
        k[0] += 1
        q, _ = best(bn, imgs[i])
        corners_cache[i] = q

    def vit_stage():
        i = k[0] % 40
        k[0] += 1
        c = np.asarray(sel[i]["corners"], float)
        im = imgs[i]
        h, w = im.shape[:2]
        q, _ = canonical_quad(c)
        x = ((torch.from_numpy(warp_canvas(im, q)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
        f = focal_elev(c, w, h)[0]
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
            net(x, torch.from_numpy(nadir_canvas(c, K, q))[None].cuda())

    torch.cuda.reset_peak_memory_stats()
    res["vit_pipeline"] = {"boardnet_params_M": round(sum(p.numel() for p in bn.parameters()) / 1e6, 2), "vits_params_M": round(sum(p.numel() for p in net.parameters()) / 1e6, 2),
                           "disk_MB": round((os.path.getsize(a.board) + os.path.getsize(a.vit)) / 1e6, 1)}
    res["vit_pipeline"]["boardnet_multiscale_refine_gpu"] = timeit(board_stage, 40, warm=3)
    res["vit_pipeline"]["vits_rectify_gpu"] = timeit(vit_stage, 100)
    res["vit_pipeline"]["peak_vram_MB"] = round(torch.cuda.max_memory_allocated() / 1e6)
    res["vit_pipeline"]["total_gpu_ms_median"] = round(res["vit_pipeline"]["boardnet_multiscale_refine_gpu"]["ms_median"] + res["vit_pipeline"]["vits_rectify_gpu"]["ms_median"], 2)
    print(json.dumps(res["vit_pipeline"]), flush=True)
    json.dump(res, open(a.out, "w"), indent=1)
