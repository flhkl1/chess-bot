"""touch_pts.jsonl -> touch_pts.fixed.jsonl: rows 14-16 were touched one lattice point ahead (labels L3,1 L2,1 L1,1 -> L2,1 L1,1 L0,1), row 17
(a second L0,1, 15 mm off) dropped; the stray '\\' row dropped. Then: rigid fit on all, residual by walking direction (even rank lines walked
a->h, odd ones h->a; the row-end points excluded), in board axes (along files = a->h, along ranks = 1->8) and as a swivel (pan) angle."""
import sys, json, numpy as np
exec(open("calib/main42/jawtip.py").read().split("src = sys.argv")[0])
SQ = 42.0
rows = [json.loads(l) for l in open("calib/main42/touch_pts.jsonl") if l.strip()]
rows = [r for r in rows if r["label"].startswith("L")]
fix = {14: "L2,1", 15: "L1,1", 16: "L0,1"}
out = []
for i, r in enumerate(rows):
    if i == 17:
        continue
    r = dict(r); r["label"] = fix.get(i, r["label"]); out.append(r)
open("calib/main42/touch_pts.fixed.jsonl", "w").write("".join(json.dumps(r) + "\n" for r in out))
labs = [r["label"] for r in out]
FR = np.array([[int(v) for v in l[1:].split(",")] for l in labs])
B = np.c_[FR * SQ, np.zeros(len(FR))]
T = np.array([tip(r["q"][:5]) for r in out])
cb, ct = B.mean(0), T.mean(0)
U, S, Vt = np.linalg.svd((B - cb).T @ (T - ct)); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T; t = ct - R @ cb
res_b = (T - (B @ R.T + t)) @ R                      # residuals in board axes
e = np.hypot(res_b[:, 0], res_b[:, 1])
print(f"{len(out)} touches after the fix: xy rms {np.sqrt((e ** 2).mean()):.1f} mm, max {e.max():.1f} mm; z rms {np.sqrt((res_b[:, 2] ** 2).mean()):.1f} mm")
mid = (FR[:, 0] > 0) & (FR[:, 0] < 8)
for name, m in (("a->h rows (even)", mid & (FR[:, 1] % 2 == 0)), ("h->a rows (odd)", mid & (FR[:, 1] % 2 == 1))):
    print(f"  {name}: mean residual along files {res_b[m, 0].mean():+5.1f} mm, along ranks {res_b[m, 1].mean():+5.1f} mm (n {m.sum()}, spread {res_b[m, 0].std():.1f})")
pan_c = np.array([0.0, 38.8])                         # the swivel axis (robot x, y; mm)
ang = []
for k in range(len(T)):
    if not mid[k]:
        continue
    v = T[k, :2] - pan_c; pred = (B[k] @ R.T + t)[:2] - pan_c
    ang.append((FR[k, 1] % 2, np.degrees(np.arctan2(v[1], v[0]) - np.arctan2(pred[1], pred[0]))))
ang = np.array(ang)
for d, name in ((0, "a->h"), (1, "h->a")):
    a = ang[ang[:, 0] == d, 1]; print(f"  swivel angle offset, {name}: {a.mean():+.2f} deg (spread {a.std():.2f})")
print(f"  -> half the difference = the play each way: {abs(ang[ang[:, 0] == 0, 1].mean() - ang[ang[:, 0] == 1, 1].mean()) / 2:.2f} deg")
