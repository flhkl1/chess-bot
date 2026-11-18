#!/usr/bin/env python3
"""Write anchors_long_<pose>.json: 3D anchor points (metres, arm frame of so101_long_<pose>.ply) used by render_blender.py to place labels.
  python src/robot/arms/assembly/anchors.py
"""
import json, sys
from pathlib import Path
import mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_assembly as B

m = B.arm_model("long")
for pose in ("ready", "stretched"):
    d = mujoco.MjData(m)
    for j, v in B.POSES[pose].items(): d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    p = lambda n: d.xpos[m.body(n).id]
    a = {"base": p("base") + [0.0, 0, 0.03], "shoulder": p("shoulder"), "elbow": p("lower_arm"), "wrist": p("wrist"),
         "gripper": d.site_xpos[m.site("gripperframe").id] + (p("gripper") - d.site_xpos[m.site("gripperframe").id]) * 0.4}
    a["upper_arm"] = (a["shoulder"] + a["elbow"]) / 2; a["forearm"] = (a["elbow"] + a["wrist"]) / 2
    (Path(__file__).resolve().parent / f"anchors_long_{pose}.json").write_text(json.dumps({k: np.round(v, 4).tolist() for k, v in a.items()}, indent=1))
    print(pose, {k: np.round(v, 3).tolist() for k, v in a.items()})
