"""jaw_cal on REAL wrist frames (no ground truth): fit the camera<-gripper transform from the jaw's own outline in a set of undistorted
wrist frames taken at different arm poses with the jaw at one opening, starting from the calibrated hand-eye. Reports the correction,
the share of the model's edge points that land on a static edge, and how far apart the fits on two halves of the frames put the TCP
(a fit that follows the jaw repeats; one that follows clutter does not).

  python jaw_cal_real.py SO101_XML HAND_EYE_JSON FRAMES_DIR [--jaw closed|none|GAP_MM] [--dump DIR]

FRAMES_DIR holds view_*.png and samples.json with K (the intrinsics of the undistorted frames).
"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from arm_long import LongArm  # noqa: E402
from grasp_world import JawWorld  # noqa: E402
from jaw_cal import JawCal, JawMesh, project  # noqa: E402
from perceive import inv  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("xml")
    ap.add_argument("hand_eye")
    ap.add_argument("frames")
    ap.add_argument("--jaw", default="closed")
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--colour_std", type=float, default=10.0)
    ap.add_argument("--dump", default=None)
    a = ap.parse_args()
    arm = LongArm(hand_eye=a.hand_eye)
    meta = json.load(open(os.path.join(a.frames, "samples.json")))
    K = np.array(meta["K"], float)
    files = sorted(glob.glob(os.path.join(a.frames, "view_*.png")))
    imgs = [cv2.imread(f) for f in files]
    size = (imgs[0].shape[1], imgs[0].shape[0])
    W = JawWorld(a.xml, arm.T_g_tcp, [])
    jq = None if a.jaw == "none" else W.q_for_gap(0.0 if a.jaw == "closed" else float(a.jaw) / 1000)
    mesh = JawMesh.from_world(W, jaw_q=jq)
    T0 = inv(arm.T_gc)
    print(f"{len(imgs)} frames {size}, K fx {K[0, 0]:.1f} fy {K[1, 1]:.1f}; mesh {len(mesh.V)} vertices; jaw {a.jaw}")
    out = {}
    for name, sel in (("all", slice(None)), ("even", slice(0, None, 2)), ("odd", slice(1, None, 2)), ("first", slice(0, len(imgs) // 2)),
                      ("second", slice(len(imgs) // 2, None))):
        cal = JawCal(mesh, K, size, scale=a.scale, min_frames=4, colour_std=a.colour_std, max_frames=200)
        for im in imgs[sel]:
            cal.add(im)
        r = cal.fit(T0)
        tcp = (r.get("T_fit", T0) @ arm.T_g_tcp)[:3, 3] * 1000
        out[name] = tcp
        print(f"{name:6s} n {cal.n:2d}: on edge {r.get('on0')} -> {r.get('on')} ok {r.get('ok')} | correction deg/mm {r.get('x')} | TCP moved "
              f"{np.round(tcp - (T0 @ arm.T_g_tcp)[:3, 3] * 1000, 2).tolist()} mm", flush=True)
        if a.dump and name == "all":
            os.makedirs(a.dump, exist_ok=True)
            S = cal.static_strength(T0)
            for j in (0, len(imgs) // 2):
                v = cv2.resize(imgs[j], None, fx=a.scale, fy=a.scale)
                v[S > cal.edge_min] = (0, 255, 255)
                for T, col in ((T0, (0, 0, 255)), (r.get("T_fit", T0), (0, 255, 0))):
                    E = mesh.edge_points(T, K, size, a.scale)
                    p = np.round(project(E, T, K, a.scale)).astype(int)
                    p = p[(p[:, 0] >= 0) & (p[:, 0] < v.shape[1]) & (p[:, 1] >= 0) & (p[:, 1] < v.shape[0])]
                    v[p[:, 1], p[:, 0]] = col
                cv2.imwrite(os.path.join(a.dump, f"real_{j:02d}.jpg"), v)
    for x, y in (("even", "odd"), ("first", "second")):
        print(f"{x} vs {y}: TCP {np.linalg.norm(out[x] - out[y]):.2f} mm apart ({np.round(out[x] - out[y], 2).tolist()})")


if __name__ == "__main__":
    main()
