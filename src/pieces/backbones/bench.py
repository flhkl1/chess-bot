"""Latency / size of every zoo trunk with RANDOM init (timing needs no weights): one board = 64 upright crops (182x140), eager PyTorch, batch 64.
GPU: fp16 autocast, median of 20 runs after 5 warm-ups; CPU: fp32, torch threads = --threads, median of --cpu_runs runs. Writes JSON rows.
  dibs submit --exclusive --cpus 8 --mem 16G --vram 6G --time 20m -- python bench.py --out results/pieces/backbones/latency.json"""
import argparse
import json
import time

import torch
from bbnets import ZOO, BackboneNet


def med(f, n, sync):
    ts = []
    for _ in range(n):
        t = time.perf_counter()
        f()
        sync()
        ts.append(time.perf_counter() - t)
    return sorted(ts)[len(ts) // 2] * 1000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--threads", type=int, default=8)
    ap.add_argument("--cpu_runs", type=int, default=5)
    ap.add_argument("--models", nargs="*", default=list(ZOO))
    a = ap.parse_args()
    torch.set_num_threads(a.threads)
    rows = []
    for n in a.models:
        net = BackboneNet(n, pretrained=False).eval()
        p = sum(x.numel() for x in net.parameters()) / 1e6
        x = torch.rand(64, 3, 182, 140)
        with torch.no_grad():
            cpu = med(lambda: net.head(net.features(x)), a.cpu_runs, lambda: None)
            r = {"name": n, "params_M": round(p, 1), "fp16_MB": round(p * 2), "cpu_ms_per_board": round(cpu, 1)}
            if torch.cuda.is_available():
                net.cuda()
                xg = x.cuda()

                def f():
                    with torch.autocast("cuda", dtype=torch.float16):
                        net.head(net.features(xg))

                for _ in range(5):
                    f()
                torch.cuda.synchronize()
                r["gpu_ms_per_board"] = round(med(f, 20, torch.cuda.synchronize), 1)
                r["gpu_peak_GB"] = round(torch.cuda.max_memory_allocated() / 1e9, 2)
                torch.cuda.reset_peak_memory_stats()
        print(r, flush=True)
        rows.append(r)
        del net
        torch.cuda.empty_cache()
    json.dump({"device": torch.cuda.get_device_name() if torch.cuda.is_available() else "cpu", "threads": a.threads, "rows": rows}, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
