#!/usr/bin/env python3
"""Real-data replay video: one of Kripner's recorded stock-teleop episodes (stock leader -> stock follower; here: the LEADER's recorded angles) drives a STOCK arm
(left, what was recorded) and the LONG arm (right, the same angles) over his 30.9 mm board.  No physics: kinematic replay of the recorded angles.
  MUJOCO_GL=egl python render_real.py OUT.mp4 [episode=1]     (through dibs; reads only the parquet joint columns, no video)"""
import glob
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import mujoco
import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import kin_tools as K  # noqa: E402
import make_arm  # noqa: E402
import render_video as RV  # noqa: E402  (put_text)

MAIN = Path(os.environ.get("CHESS_BOT_MAIN", common.REPO.parent / "chess-bot"))
DATA = MAIN / "data/lerobot/Kripi/so101-chess-king-moves-real"
CELL, CEN_FWD = 0.2475 / 8, 0.238
W, H = 960, 1080


def model_for(ue, fe, name):
    xml, _ = make_arm.build(ue, fe, name, Path(tempfile.gettempdir()) / "leader_stock_vis", dynamics_only=False)
    spec = mujoco.MjSpec.from_file(str(xml))
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    import wrist_hw  # noqa: E402
    if wrist_hw.enabled():                      # IK_WRIST_HW=1: the follower carries the hex-nut mount + camera module
        wrist_hw.add(spec)
    next(b for b in spec.bodies if b.name == "base").pos = [0, 0, 0.0055]
    Wd = spec.worldbody
    spec.add_material(name="floor", rgba=[0.55, 0.52, 0.47, 1]); spec.add_material(name="lt", rgba=[0.90, 0.80, 0.62, 1]); spec.add_material(name="dk", rgba=[0.42, 0.27, 0.16, 1])
    Wd.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1], material="floor", contype=0, conaffinity=0)
    for i in range(8):
        for j in range(8):
            Wd.add_geom(name=f"sq{i}{j}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[CELL / 2, CELL / 2, 0.0118], pos=[CEN_FWD + (j - 3.5) * CELL, (3.5 - i) * CELL, 0.0118],
                        material="lt" if (i + j) % 2 else "dk", contype=0, conaffinity=0)
    Wd.add_light(name="sun", pos=[0.3, -0.3, 1.2], dir=[-0.2, 0.3, -1], diffuse=[0.65, 0.65, 0.65], castshadow=False)
    Wd.add_light(name="fill", pos=[-0.4, 0.4, 0.8], dir=[0.4, -0.4, -0.8], diffuse=[0.3, 0.3, 0.3], castshadow=False)
    cam = Wd.add_camera(name="c", pos=[0.10, -0.80, 0.95], fovy=52)
    tgt = np.array([0.30, 0.02, 0.17]); eye = np.array(cam.pos)
    z = eye - tgt; z /= np.linalg.norm(z); x = np.cross([0, 0, 1], z); x /= np.linalg.norm(x); y = np.cross(z, x)
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.stack([x, y, z], 1).flatten()); cam.quat = list(q)
    m = spec.compile()
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    m.vis.quality.offsamples = 8; m.vis.quality.shadowsize = 8192
    return m


def main():
    out = sys.argv[1]; e = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    sys.path.insert(0, str(MAIN / "third_party/vla-chess"))
    from arm import mapping as MP
    df = pd.concat([pd.read_parquet(f, columns=["action", "episode_index"]) for f in sorted(glob.glob(str(DATA / "data/chunk-000/*.parquet")))])
    A = np.stack(df[df.episode_index == e]["action"].values).astype(float)
    import json
    task = json.load(open(DATA / "meta/moves.json"))["moves"][str(e)]["task"]
    q5, jaw = MP.urdf_from_deg(A)
    q = np.column_stack([q5, jaw])
    n = int(len(q) / 30 * 25)
    ts = np.arange(n) * 30 / 25
    qi = np.array([np.interp(ts, np.arange(len(q)), q[:, k]) for k in range(6)]).T
    ms, ml = model_for(0, 0, "stock_real"), model_for(140, 150, "long_real")
    ds, dl = mujoco.MjData(ms), mujoco.MjData(ml)
    adr = [[m.joint(nm).qposadr[0] for nm in common.ARM_JOINTS + ["gripper"]] for m in (ms, ml)]
    rs, rl = mujoco.Renderer(ms, H, W), mujoco.Renderer(ml, H, W)
    st, lg = K.stock(), K.long_arm()
    proc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{2 * W}x{H}", "-r", "25", "-i", "-", "-an",
                             "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-preset", "slow", out], stdin=subprocess.PIPE)
    for qq in qi:
        imgs = []
        for m, d, a, r in ((ms, ds, adr[0], rs), (ml, dl, adr[1], rl)):
            for k, v in zip(a, qq):
                d.qpos[k] = v
            mujoco.mj_forward(m, d); r.update_scene(d, camera="c"); imgs.append(r.render().copy())
        img = np.concatenate(imgs, axis=1); cv2.line(img, (W, 0), (W, H), (255, 255, 255), 3)
        rs_, rl_ = np.linalg.norm(st.rel(qq[:5])[:2]) * 1000, np.linalg.norm(lg.rel(qq[:5])[:2]) * 1000
        RV.put_text(img, ["STOCK arm: what was recorded", f"reach {rs_:3.0f} mm"], (14, 36), 0.8)
        RV.put_text(img, ["LONG arm: the SAME joint angles", f"reach {rl_:3.0f} mm  (x{rl_ / max(rs_, 1):.2f})"], (W + 14, 36), 0.8)
        RV.put_text(img, [f"real SO-101 teleop (Kripner, episode {e}): {task}; board = his 30.9 mm squares"], (14, H - 18), 0.72, (255, 235, 120))
        proc.stdin.write(img.tobytes())
    proc.stdin.close(); proc.wait()


if __name__ == "__main__":
    main()
