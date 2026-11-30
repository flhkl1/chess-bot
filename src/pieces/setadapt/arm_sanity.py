"""Sanity of a fine-tuned arm model (cb-nza0): does it read its OWN support photo (clean, and with the training augmentation) correctly?
  python arm_sanity.py --arm DIR --ep EPDIR --items items.json --names a,b"""
import argparse, json, os, sys
import numpy as np, torch
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import chesscog_arm as C

ap = argparse.ArgumentParser()
for k in ("arm", "ep", "items", "names"):
    ap.add_argument("--" + k, required=True)
a = ap.parse_args()
items = {i["id"]: i for i in json.load(open(a.items))}
eps = {e["name"]: e for e in json.load(open(f"{a.ep}/episodes_eval.json"))}
base = {k: v.float() if v.is_floating_point() else v for k, v in torch.load(C.CKPT, map_location="cpu").items()}
for nm in a.names.split(","):
    e = eps[nm]
    im, c, K = C.load_item(items[e["support"][0]])
    y = np.array(items[e["support"][0]]["y"])
    sd = {k: v.float() if v.is_floating_point() else v for k, v in torch.load(f"{a.arm}/models/{nm}.pt", map_location="cpu").items()}
    for tag, s in (("base", base), ("finetuned", sd)):
        net = C.new_net(s, True)
        rng = np.random.default_rng(1)
        clean = C.read(net, [C.canvas_of(im, c, K, None)])[0].argmax(1)
        aug = np.mean([(C.read(net, [C.canvas_of(im, c, K, rng, True)])[0].argmax(1) == y).mean() for _ in range(8)])
        # same image through the QUERY path of another board of the same set
        q = items[e["queries"][0]]
        print(f"{nm[-12:]} {tag}: own support clean acc {(clean == y).mean():.3f}  augmented acc {aug:.3f}", flush=True)
