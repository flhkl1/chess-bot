"""Profile the training path: dataset-only time per batch (workers 0 and 5) and model fwd+bwd time per batch for upright vs uprightel (synthetic canvases + real nadirs)."""
import json
import sys
import time

import torch

sys.path[:0] = ["src/pieces/real", "src/pieces/real/stress", "src/pieces", "src/board"]
from crop_models import make_net
from data_real import RealIndex, RealSquareDataset
from torch.utils.data import DataLoader

idx = RealIndex()
items = idx.split("train")[:200] + json.load(open("data/pieces/multiset/items_samryan.json"))[:100] + json.load(open("data/pieces/multiset/items_cls_train.json"))[:100]
ds = RealSquareDataset(idx, items, True)
t0 = time.time()
for k in range(0, len(items), 7):
    ds[k]
print("dataset only, workers 0: %.3f s per item over %d items" % ((time.time() - t0) / len(range(0, len(items), 7)), len(range(0, len(items), 7))), flush=True)
for src, sl in (("chessred", slice(0, 200)), ("samryan", slice(200, 300)), ("video", slice(300, 400))):
    t0 = time.time()
    n = 0
    for k in range(sl.start, sl.stop, 5):
        ds[k]
        n += 1
    print(f"  {src}: {(time.time() - t0) / n:.3f} s per item", flush=True)
dl = DataLoader(ds, batch_size=2, shuffle=True, num_workers=3, drop_last=True)
t0 = time.time()
for i, b in enumerate(dl):
    if i == 100:
        break
print("dataloader workers 3: %.3f s per batch (100 batches)" % ((time.time() - t0) / 100), flush=True)
batch = next(iter(dl))
for arch in ("dinos-ft-upright", "dinos-ft-uprightel"):
    net = make_net(arch).cuda()
    opt = torch.optim.AdamW(net.parameters(), 1e-5)
    x, nad = batch["x"].cuda(), batch["nadir"].cuda()
    for it in range(25):
        if it == 5:
            torch.cuda.synchronize()
            t0 = time.time()
        with torch.autocast("cuda", dtype=torch.float16):
            o = net(x, nad)
        loss = o["type"].float().mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
    torch.cuda.synchronize()
    print(arch, "fwd+bwd: %.3f s per batch, peak VRAM %.2f GB" % ((time.time() - t0) / 20, torch.cuda.max_memory_allocated() / 1e9), flush=True)
    del net, opt
    torch.cuda.empty_cache()
