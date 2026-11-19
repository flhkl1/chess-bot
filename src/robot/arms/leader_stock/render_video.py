#!/usr/bin/env python3
"""Side-by-side 1080p video: the STOCK leader (left) is held at the operator's joint angles; the LONG follower (right) copies them through the LeRobot
teleop chain (replay_<case>_nominal.npz) and does the move on a 57 mm board with a 25 mm border.  Rendered on the GPU:
  IK_CHESS_ROOT=... MUJOCO_GL=egl python render_video.py OUT.mp4 e7e5 h8h6 [--still IDX_FRAC ...]   (through dibs, --vram 1G)
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
common.import_ik()
import kin_tools as K  # noqa: E402
import make_arm  # noqa: E402,F401
import plan_operator as PO  # noqa: E402
from ik_chess import scene as SC  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402

OUT = common.REPO / "results" / "leader_stock"
W_L, W_R, H = 640, 1280, 1080


def leader_model():
    """Stock SO-101 (visual meshes) on a desk with a clamp block, for the left panel."""
    xml, _ = make_arm.build(0, 0, "stock_vis", Path(tempfile.gettempdir()) / "leader_stock_vis", dynamics_only=False)
    spec = mujoco.MjSpec.from_file(str(xml))
    W = spec.worldbody
    spec.add_material(name="desk", rgba=[0.55, 0.45, 0.33, 1])
    spec.add_material(name="wall", rgba=[0.80, 0.82, 0.86, 1])
    W.add_geom(name="desk", type=mujoco.mjtGeom.mjGEOM_BOX, size=[1.5, 1.5, 0.01], pos=[0.1, 0, -0.011], material="desk", contype=0, conaffinity=0)
    spec.add_material(name="wallm", rgba=[0.74, 0.77, 0.82, 1])
    W.add_geom(name="wall", type=mujoco.mjtGeom.mjGEOM_BOX, size=[1.5, 0.01, 1.0], pos=[0.1, 1.0, 0.9], material="wallm", contype=0, conaffinity=0)
    W.add_light(name="sun", pos=[0.3, -0.3, 1.2], dir=[-0.2, 0.3, -1], diffuse=[0.65, 0.65, 0.65], castshadow=False)
    W.add_light(name="fill", pos=[-0.4, 0.4, 0.8], dir=[0.4, -0.4, -0.8], diffuse=[0.3, 0.3, 0.3], castshadow=False)
    cam = W.add_camera(name="c", pos=[-0.30, -0.66, 0.70], fovy=68)
    tgt = np.array([0.10, -0.08, 0.08]); eye = np.array(cam.pos)
    z = eye - tgt; z /= np.linalg.norm(z); x = np.cross([0, 0, 1], z); x /= np.linalg.norm(x); y = np.cross(z, x)
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.stack([x, y, z], 1).flatten()); cam.quat = list(q)
    m = spec.compile()
    return m


def hq(m):
    m.vis.global_.offwidth = max(m.vis.global_.offwidth, W_R)
    m.vis.global_.offheight = max(m.vis.global_.offheight, H)
    m.vis.quality.offsamples = 8
    m.vis.quality.shadowsize = 8192


def put_text(img, lines, org, sc=0.75, col=(255, 255, 255), th=2):
    for i, l in enumerate(lines):
        y = org[1] + int(i * 34 * sc / 0.75)
        cv2.putText(img, l, (org[0], y), cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), th + 3, cv2.LINE_AA)
        cv2.putText(img, l, (org[0], y), cv2.FONT_HERSHEY_SIMPLEX, sc, col, th, cv2.LINE_AA)


def main():
    pos = sys.argv[1:sys.argv.index("--still")] if "--still" in sys.argv else sys.argv[1:]
    args = [a for a in pos if not a.startswith("--")]
    out, cases = args[0], args[1:]
    stills = [float(a) for a in sys.argv[sys.argv.index("--still") + 1:]] if "--still" in sys.argv else None
    ml = leader_model(); hq(ml); dl = mujoco.MjData(ml)
    qadr_l = [ml.joint(n).qposadr[0] for n in common.ARM_JOINTS + ["gripper"]]
    lay = layout_for(PO.SQ, PO.ARM, robot_white=True, border=PO.BORDER)
    mf, meta = SC.build(lay, arm=PO.ARM)
    hq(mf); df = mujoco.MjData(mf)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE      # from behind and above the robot: the whole arm and the far corners in view
    cam.lookat[:] = [0.0, 0.40, 0.08]; cam.distance = 1.25; cam.azimuth = 78; cam.elevation = -38
    rl = mujoco.Renderer(ml, H, W_L); rf = mujoco.Renderer(mf, H, W_R)
    st, lg = K.stock(), K.long_arm()
    proc = None
    if stills is None:
        proc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W_L + W_R}x{H}", "-r", "25", "-i", "-", "-an",
                                 "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-preset", "slow", out], stdin=subprocess.PIPE)
    first = True
    for case in cases:
        d = np.load(OUT / f"replay_{case}_nominal.npz")
        fr, ql = d["frames"], d["q_leader"]
        uci = str(np.load(OUT / f"operator_{case}.npz")["uci"])
        n = len(fr)
        picks = range(n) if stills is None else [int(f * (n - 1)) for f in stills]
        for i in picks:
            q = ql[min(2 * (i + 1), len(ql) - 1)]
            for a, v in zip(qadr_l, q):
                dl.qpos[a] = v
            mujoco.mj_forward(ml, dl)
            rl.update_scene(dl, camera="c"); a = rl.render().copy()
            df.qpos[:] = fr[i]; mujoco.mj_forward(mf, df)
            rf.update_scene(df, camera=cam); b = rf.render().copy()
            img = np.concatenate([a, b], axis=1)
            cv2.line(img, (W_L, 0), (W_L, H), (255, 255, 255), 3)
            p_l, p_f = st.rel(q[:5]), lg.rel(q[:5])
            r_l, r_f = np.linalg.norm(p_l[:2]) * 1000, np.linalg.norm(p_f[:2]) * 1000
            put_text(img, ["STOCK LEADER (hand)", f"reach {r_l:3.0f} mm"], (14, 36), 0.8)
            put_text(img, ["LONG FOLLOWER (+140/+150 mm), 57 mm board", f"reach {r_f:3.0f} mm   (x{r_f / max(r_l, 1):.2f})   move {uci}"], (W_L + 14, 36), 0.8)
            names = ["pan", "lift", "elbow", "wflex", "roll"]
            ang = " ".join(f"{nm} {np.degrees(v):+.0f}" for nm, v in zip(names, q[:5]))
            put_text(img, [f"same joint angles (deg) on both: {ang}"], (W_L + 14, H - 18), 0.7, (255, 235, 120))
            if proc is not None:
                proc.stdin.write(img.tobytes())
            else:
                cv2.imwrite(f"{out}_{case}_{i:04d}.png", img[:, :, ::-1])
        if proc is not None:
            for _ in range(40):
                proc.stdin.write(img.tobytes())
    if proc is not None:
        proc.stdin.close(); proc.wait()


if __name__ == "__main__":
    main()
