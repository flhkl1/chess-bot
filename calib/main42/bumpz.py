"""The jaw tips rested on the board at the look-calib grasp hold (Andrew: 'you bumped into the board'): FK of the MEASURED joints there says
how high the model puts the tips above its board top -> the board model's height error after the spring came off."""
import sys, json, numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json"); tw = Twin(cfg, load_model(cfg.board_model))
bm = json.load(open(cfg.board_model)); o, n = np.array(bm["origin_mm"]), np.array(bm["normal"])
rows = [json.loads(l) for l in open(sys.argv[1] + "/joints.jsonl")]
hold = [r for r in rows if r["phase"] == "descent"][-15:]
for tag, key in (("commanded", "cmd"), ("measured", "meas")):
    z = [(tw.tcp_of(r[key][:5]) * 1000.0 - o) @ n for r in hold]
    print(f"{tag:9s}: TCP {np.mean(z):5.1f} mm over the model's board top -> jaw tips (TCP - 6.0) {np.mean(z) - 6.0:+5.1f} mm")
print("lift cmd-meas deg:", round(float(np.degrees(np.mean([r['cmd'][1] - r['meas'][1] for r in hold]))), 2),
      " loads %:", hold[-1].get("load"))
