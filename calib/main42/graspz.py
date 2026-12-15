import json, sys, numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json"); tw = Twin(cfg, load_model(cfg.board_model))
bm = json.load(open(cfg.board_model)); top = bm["top_surface_z_mm"]
rows = [json.loads(l) for l in open(sys.argv[1] + "/joints.jsonl")]
from itertools import groupby
print("phases:", [k for k, _ in groupby(r["phase"] for r in rows)][:30])
zc = np.array([tw.tcp_of(r["cmd"][:5])[2] * 1000 for r in rows]); zm = np.array([tw.tcp_of(r["meas"][:5])[2] * 1000 for r in rows])
for i in np.where((zc[1:-1] <= zc[:-2]) & (zc[1:-1] <= zc[2:]) & (zc[1:-1] < top + 40))[0][:6] + 1:
    r = rows[i]; pc, pm_ = tw.tcp_of(r["cmd"][:5]) * 1000, tw.tcp_of(r["meas"][:5]) * 1000
    print(f"t {r['t']:.1f} {r['phase']}: TCP cmd z {pc[2]:.1f} (above board {pc[2] - top:+.1f}) meas z {pm_[2]:.1f} (above {pm_[2] - top:+.1f}); "
          f"xy cmd ({pc[0]:.1f},{pc[1]:.1f}) meas ({pm_[0]:.1f},{pm_[1]:.1f}); joints cmd-meas deg {np.round(np.degrees(np.array(r['cmd'][:5]) - np.array(r['meas'][:5])), 2).tolist()}; "
          f"sent-cmd deg {np.round(np.degrees(np.array(r['sent'][:5]) - np.array(r['cmd'][:5])), 2).tolist()}")
