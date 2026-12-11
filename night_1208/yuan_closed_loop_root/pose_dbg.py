"""The gripper's orientation at every look of a run: tilt and jaw heading by FK (measured joints), how far the jaw axis is from
level (the height difference between the two pads at the jaw's opening), and what the camera says about the orientation.
pose_dbg.py OUT_DIR GAP_MM"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401
from real.cli import build, common  # noqa: E402

ap = argparse.ArgumentParser()
common(ap)
a = ap.parse_args(["--config", "calib/ik_real_long.json", "--no-cameras"])
a.cmd = "dry"
ses = build(a)
tw = ses.twin
d, gap = sys.argv[1], float(sys.argv[2]) / 1000
meta = json.load(open(os.path.join(d, "run_meta.json")))
T_RB = np.array(meta["T_RB"])
Rb = T_RB[:3, :3]
recs = [json.loads(x) for x in open(os.path.join(d, "looks.jsonl"))]
print("tag: FK tilt deg, jaw heading deg, jaw axis out of level deg -> pad height difference at this opening; TCP z over the board (FK); wrist flex / roll deg; camera vs FK rotation deg")
for r in recs:
    if "q" not in r or "T_cam_pred" not in r:
        continue
    q = np.array(r["q"], float)
    p, ax, j = tw.kin.tilt_yaw(q[:5])
    tilt, yaw = tw.kin.tilt_yaw_deg(q[:5])
    L = tw.L
    if L.scene_tilt:
        Rs = np.asarray(L.scene_tilt, float).reshape(3, 3).T
        ax, j = Rs @ ax, Rs @ j
    nb = Rb[:, 2]                                   # the board's normal in the robot frame
    jz = float(j @ nb)
    az = float(np.degrees(np.arccos(np.clip(-(ax @ nb), -1, 1))))
    s = f"{r['tag']:>10}: tilt {tilt:+6.1f}, heading {np.degrees(yaw):+7.1f}, approach {az:4.1f} deg from the board normal, jaw axis {np.degrees(np.arcsin(jz)):+5.1f} deg out of level -> {abs(jz) * gap * 1000:4.1f} mm; "
    s += f"TCP z {r['tcp_fk_mm'][2]:5.1f}; joints deg {np.round(np.degrees(q), 1).tolist()}"
    if r.get("board"):
        Rm, Rp = np.array(r["T_cam_meas"])[:3, :3], np.array(r["T_cam_pred"])[:3, :3]
        dR = Rm @ Rp.T
        ang = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
        w = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
        w = w / max(np.linalg.norm(w), 1e-9) * ang
        s += f"; camera vs prediction {ang:.1f} deg (about B x, y, z: {np.round(w, 1).tolist()})"
    print(s)
