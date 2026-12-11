"""Robust look at the touches: fit on the best 60 %, then per touch (in recorded order) the residual and the NEAREST lattice point."""
import sys, json, numpy as np
exec(open("calib/main42/jawtip.py").read().split("src = sys.argv")[0])
SQ = 42.0
rows = [json.loads(l) for l in open("calib/main42/touch_pts.jsonl") if l.strip()]
rows = [r for r in rows if r["label"].startswith("L")]
labs = [r["label"] for r in rows]
B = np.array([[int(l[1:].split(",")[0]) * SQ, int(l[1:].split(",")[1]) * SQ, 0.0] for l in labs])
T = np.array([tip(r["q"][:5]) for r in rows])
def fit(idx):
    cb, ct = B[idx].mean(0), T[idx].mean(0)
    U, S, Vt = np.linalg.svd((B[idx] - cb).T @ (T[idx] - ct))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T
    return R, ct - R @ cb
idx = np.arange(len(B))
for it in range(6):
    R, t = fit(idx)
    e = np.linalg.norm((T - (B @ R.T + t))[:, :2], axis=1)
    idx = np.argsort(e)[: max(10, int(0.6 * len(B)))]
R, t = fit(idx)
loc = (T - t) @ R                                      # touches in board coordinates (mm)
res = T - (B @ R.T + t)
for i, (l, r_, p) in enumerate(zip(labs, res, loc)):
    nf, nr = np.round(p[0] / SQ), np.round(p[1] / SQ)
    flag = "" if (int(nf), int(nr)) == tuple(int(v) for v in l[1:].split(",")) else f"  <-- nearest L{int(nf)},{int(nr)}"
    print(f"{i:2d} {l:>5}: xy {r_[0]:+6.1f} {r_[1]:+6.1f} (|{np.hypot(r_[0], r_[1]):4.1f}|)  board ({p[0]:6.1f}, {p[1]:6.1f}){flag}")
e = np.linalg.norm(res[:, :2], axis=1)
print(f"inliers (best 60 %): rms {np.sqrt((e[idx] ** 2).mean()):.1f} mm; all: rms {np.sqrt((e ** 2).mean()):.1f}, max {e.max():.1f}")
