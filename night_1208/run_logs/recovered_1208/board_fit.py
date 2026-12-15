"""Board-model correction from the wrist loop's looks: TCP from the camera pose solved on the board corners vs TCP from FK, in the board frame.
A rigid in-plane fit (dx, dy, yaw about the board centre) of the xy differences; dz reported against the reach (sag)."""
import json, sys, glob, os
import numpy as np
Y = "/home/jack/Desktop/chess/yuan-closed-loop/out"
HOPS = sys.argv[1].split(",") if len(sys.argv) > 1 else "n1 n2 n3 n4 t01 t02 t03 t04 t05 t06 t07b t08 t09 t10 t10b hf1 hf2 hf3 hf4".split()
rows = []
for h in HOPS:
    p = f"{Y}/{h}/loop_log.json"
    if not os.path.exists(p): continue
    meta = json.load(open(f"{Y}/{h}/run_meta.json"))
    Tct = np.array(meta["T_cam_tcp_nominal"], float)            # TCP in the camera frame (4x4) or camera->TCP
    for e in json.load(open(p)):
        if "T_cam_meas" not in e or "T_cam_fk" not in e: continue
        if e.get("n", 0) < 6 or e.get("rms_px", 9) > 3.0: continue
        Tm, Tf = np.array(e["T_cam_meas"]), np.array(e["T_cam_fk"])
        tm, tf = (Tm @ Tct)[:3, 3], (Tf @ Tct)[:3, 3]
        rows.append((h, e["tag"], tf * 1000, tm * 1000, e["n"]))
print(f"{len(rows)} looks with a board pose from {len(set(r[0] for r in rows))} hops")
# sanity: does T_cam_fk @ Tct reproduce the logged FK TCP?
F = np.array([r[2] for r in rows]); M = np.array([r[3] for r in rows])
def fit(F, M):
    a, b = F[:, :2], M[:, :2]
    ca, cb = a.mean(0), b.mean(0)
    H = (a - ca).T @ (b - cb); U, S, Vt = np.linalg.svd(H); R = Vt.T @ U.T
    if np.linalg.det(R) < 0: Vt[1] *= -1; R = Vt.T @ U.T
    t = cb - R @ ca
    res = b - (a @ R.T + t)
    return R, t, res
R, t, res = fit(F, M)
yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
print(f"ALL: board vs model: dx {t[0]:+.1f} mm, dy {t[1]:+.1f} mm, yaw {yaw:+.2f} deg | residual {np.sqrt((res**2).sum(1).mean()):.1f} mm rms, max {np.linalg.norm(res,axis=1).max():.1f}")
d = M - F
print(f"     plain offset (no yaw): mean d {d[:,0].mean():+.1f} / {d[:,1].mean():+.1f} mm, spread {d[:,0].std():.1f} / {d[:,1].std():.1f}; dz {d[:,2].mean():+.1f} mm (vision below FK = sag)")
# per square (by the commanded xy of the look -> nearest square)
sq = lambda xy: "abcdefgh"[int(np.clip(round(xy[0] / 42 + 3.5), 0, 7))] + str(int(np.clip(round(xy[1] / 42 + 3.5), 0, 7)) + 1)
by = {}
for (h, tag, f, m, n), r_ in zip(rows, res):
    by.setdefault(sq(f[:2]), []).append((np.linalg.norm(r_), m - f, np.hypot(*f[:2])))
print("per square: n, residual mm after the fit, raw dxy, dz")
for k in sorted(by, key=lambda s: (s[1], s[0])):
    v = by[k]; dd = np.mean([x[1] for x in v], 0)
    print(f"  {k}: {len(v):2d}  res {np.mean([x[0] for x in v]):4.1f}  raw {dd[0]:+5.1f} {dd[1]:+5.1f}  dz {dd[2]:+5.1f}")
for name, sel in (("before 23:45 (n1-t06)", "n1 n2 n3 n4 t01 t02 t03 t04 t05 t06"), ("after (t07b-hf4)", "t07b t08 t09 t10 t10b hf1 hf2 hf3 hf4")):
    k = [i for i, r in enumerate(rows) if r[0] in sel.split()]
    if len(k) < 3: continue
    R2, t2, r2 = fit(F[k], M[k])
    print(f"{name}: {len(k)} looks: dx {t2[0]:+.1f} dy {t2[1]:+.1f} yaw {np.degrees(np.arctan2(R2[1,0],R2[0,0])):+.2f} | res {np.sqrt((r2**2).sum(1).mean()):.1f} mm rms")
np.save("/tmp/claude-1000/-home-jack-Desktop-chess/f7a97b5f-b4d2-4053-91ab-b5528837ff2a/scratchpad/board_looks.npy", np.c_[F, M])

# ---- board offset vs hand-eye: d_i = t_board + R(theta) p_i (yaw about the centre) + R(heading_i) e  (e: a hand-eye xy error, gripper frame)
H = []
for h in HOPS:
    p = f"{Y}/{h}/loop_log.json"
    if not os.path.exists(p): continue
    meta = json.load(open(f"{Y}/{h}/run_meta.json")); Tct = np.array(meta["T_cam_tcp_nominal"], float)
    for e in json.load(open(p)):
        if "T_cam_meas" not in e or "T_cam_fk" not in e or e.get("n", 0) < 6 or e.get("rms_px", 9) > 3.0: continue
        Rg = (np.array(e["T_cam_meas"]) @ Tct)[:3, :3]
        H.append(np.degrees(np.arctan2(Rg[1, 0], Rg[0, 0])))
H = np.array(H)
print(f"gripper heading over the looks: min {H.min():.0f}, max {H.max():.0f}, std {H.std():.0f} deg")
th = np.radians(H)
A, bvec = [], []
for (f, m, c, s) in zip(F, M, np.cos(th), np.sin(th)):
    # unknowns: tx, ty, w (small yaw: d += w * (-y, x)), ex, ey
    A.append([1, 0, -f[1], c, -s]); bvec.append(m[0] - f[0])
    A.append([0, 1, f[0], s, c]); bvec.append(m[1] - f[1])
A, bvec = np.array(A), np.array(bvec)
x, *_ = np.linalg.lstsq(A, bvec, rcond=None)
r = bvec - A @ x
cov = np.linalg.inv(A.T @ A) * (r @ r) / max(1, len(bvec) - 5)
sd = np.sqrt(np.diag(cov))
print(f"joint fit: board dx {x[0]:+.1f}±{sd[0]:.1f} dy {x[1]:+.1f}±{sd[1]:.1f} mm, yaw {np.degrees(x[2]):+.2f}±{np.degrees(sd[2]):.2f} deg | hand-eye ex {x[3]:+.1f}±{sd[3]:.1f} ey {x[4]:+.1f}±{sd[4]:.1f} mm | res {np.sqrt((r.reshape(-1,2)**2).sum(1).mean()):.1f} mm rms")
