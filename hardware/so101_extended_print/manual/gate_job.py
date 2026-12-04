import json, sys, pathlib, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J
S = J.scene(); out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
pts = np.array([np.array(S["poses"]["gate"][p["id"]])[:3, 3] for p in S["parts"]]); c = pts.mean(0)
cams = {"gate_a": J.cam(c, -50, 25, 0.9), "gate_b": J.cam(c, 40, 20, 0.9)}
job = dict(res=[1200, 1200], transparent=True, frames=[dict(out=str(out/f"bl_{k}.png"), cam=v, objs=J.objs(S, "gate")) for k, v in cams.items()])
json.dump(job, open(out/"gate_job.json", "w")); json.dump({k: v for k, v in cams.items()}, open(out/"gate_cams.json", "w"))
