"""Offline check of jaw_cal on frames of finished physics runs: the renderer placed the jaw with the TRUE camera-to-gripper transform
(arm.T_gc), so start the fit from that transform with a drawn hand-eye error (as the benchmark's tiers draw it) and see how far the
recovered TCP (in the camera frame) is from the true one, before and after.

  python jaw_cal_test.py SO101_XML HAND_EYE_JSON INTRINSICS_JSON RUN [RUN ...] [--eps 0,1,2] [--he_mm 2.1 --he_deg 0.9] [--draws 3]
                         [--tags hover0,d65_0,d45_0,pre0] [--dump DIR]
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
from jaw_cal import JawCal, JawMesh, project, rodrigues  # noqa: E402
from perceive import inv  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("xml")
    ap.add_argument("hand_eye")
    ap.add_argument("intrinsics")
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--eps", default=None)
    ap.add_argument("--cond", default="loop")
    ap.add_argument("--he_mm", type=float, default=2.1)
    ap.add_argument("--he_deg", type=float, default=0.9)
    ap.add_argument("--draws", type=int, default=3)
    ap.add_argument("--tags", default="hover0,d65_0,d45_0,pre0")
    ap.add_argument("--colour_std", type=float, default=10.0)
    ap.add_argument("--min_frames", type=int, default=3)
    ap.add_argument("--scale", type=float, default=0.5)
    ap.add_argument("--dump", default=None)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    arm = LongArm(hand_eye=a.hand_eye)
    K = np.array(json.load(open(a.intrinsics))["K"], float)
    K[0, 1] = 0.0
    K[1, 1] = K[0, 0]                            # as sim_pick: Blender renders square pixels
    mesh = JawMesh.from_world(JawWorld(a.xml, arm.T_g_tcp, []))
    print(f"jaw mesh: {len(mesh.V)} vertices, {len(mesh.F)} triangles")
    T_true = inv(arm.T_gc)                       # gripper_link in the camera frame
    tcp_true = (T_true @ arm.T_g_tcp)[:3, 3]
    rng = np.random.default_rng(a.seed)
    tags = a.tags.split(",")
    rows = []
    for run in a.runs:
        eps = sorted(e for e in glob.glob(os.path.join(run, "ep[0-9]*")) if os.path.isdir(e))
        if a.eps:
            eps = [e for e in eps if int(os.path.basename(e)[2:]) in [int(x) for x in a.eps.split(",")]]
        for ep in eps:
            files = []
            for t in tags:
                f = [p for p in glob.glob(os.path.join(ep, "img", f"{a.cond}_*_{t}.jpg")) if "_ann" not in p and "_side" not in p]
                files += f[:1]
            if len(files) < a.min_frames:
                continue
            imgs = [cv2.imread(f) for f in files]
            size = (imgs[0].shape[1], imgs[0].shape[0])
            Ks = K.copy()
            cal = JawCal(mesh, Ks, size, scale=a.scale, min_frames=a.min_frames, colour_std=a.colour_std)
            for im in imgs:
                cal.add(im)
            for j in range(a.draws):
                D = np.eye(4)
                D[:3, :3], D[:3, 3] = rodrigues(np.radians(a.he_deg) * rng.normal(0, 1, 3)), a.he_mm / 1000 * rng.normal(0, 1, 3)
                T0 = inv(arm.T_gc @ D)           # as sim_pick draws T_gc_est
                r = cal.fit(T0)
                e0 = ((T0 @ arm.T_g_tcp)[:3, 3] - tcp_true) * 1000
                e1 = ((r["T_fit"] @ arm.T_g_tcp)[:3, 3] - tcp_true) * 1000 if "T_fit" in r else e0
                rows.append((np.linalg.norm(e0), np.linalg.norm(e1), r.get("ok", False)))
                print(f"{os.path.basename(run)} {os.path.basename(ep)} draw {j}: TCP error {np.linalg.norm(e0):5.2f} -> {np.linalg.norm(e1):5.2f} mm "
                      f"(xyz {np.round(e1, 2).tolist()}) on edge {r.get('on0')} -> {r.get('on')} ok {r.get('ok')} {r.get('why', '')} x {r.get('x')}", flush=True)
                if a.dump and j == 0:
                    os.makedirs(a.dump, exist_ok=True)
                    st = cal.static_strength() > cal.edge_min
                    v = cv2.resize(imgs[-1], None, fx=a.scale, fy=a.scale)
                    v[st] = (0, 255, 255)
                    E = mesh.edge_points(r.get("T_fit", T0), Ks, size, a.scale)
                    for T, col in ((T0, (0, 0, 255)), (r.get("T_fit", T0), (0, 255, 0))):
                        p = np.round(project(E, T, Ks, a.scale)).astype(int)
                        p = p[(p[:, 0] >= 0) & (p[:, 0] < v.shape[1]) & (p[:, 1] >= 0) & (p[:, 1] < v.shape[0])]
                        v[p[:, 1], p[:, 0]] = col
                    cv2.imwrite(os.path.join(a.dump, f"{os.path.basename(run)}_{os.path.basename(ep)}.jpg"), v)
    R = np.array([(x[0], x[1]) for x in rows])
    ok = np.array([x[2] for x in rows])
    if len(R):
        print(f"{len(R)} fits: TCP error before median {np.median(R[:, 0]):.2f} p90 {np.percentile(R[:, 0], 90):.2f} max {R[:, 0].max():.2f} mm; "
              f"after (all) median {np.median(R[:, 1]):.2f} p90 {np.percentile(R[:, 1], 90):.2f} max {R[:, 1].max():.2f}; accepted {ok.sum()}/{len(ok)}"
              + (f": median {np.median(R[ok, 1]):.2f} p90 {np.percentile(R[ok, 1], 90):.2f} max {R[ok, 1].max():.2f}" if ok.any() else ""))


if __name__ == "__main__":
    main()
