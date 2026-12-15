import sys, json, numpy as np, cv2
cur = cv2.imread("calib/main42/tri5/frame_overhead.png").astype(np.float32); emp = cv2.imread("calib/main42/empty2_overhead.png").astype(np.float32)
cams = {c["name"]: c for c in json.load(open("calib/extrinsics_long.json"))}; bm = json.load(open("calib/board_model_long.json"))
o, fd, rd, n = (np.array(bm[k], float) for k in ("origin_mm", "files_dir", "ranks_dir", "normal")); SQ = bm["square_mm"]
c = cams["overhead"]; K = np.array(c["K"]); Tcr = np.linalg.inv(np.array(c["T_rc"])); P = K @ Tcr[:3, :4]
proj = lambda X: (lambda x: x[:2] / x[2])(P @ np.r_[X, 1.0])
X0 = np.array([32.8, 494.0, 0.0]); X0[2] = (n @ o - n[:2] @ X0[:2]) / n[2]
u1 = np.cross(n, fd); u1 /= np.linalg.norm(u1); u2 = np.cross(n, u1)
cyl = [proj(X0 + 16 * (np.cos(a) * u1 + np.sin(a) * u2) + h * n) for a in np.linspace(0, 6.28, 24, endpoint=False) for h in (0.0, 60.0)]
m = np.zeros(cur.shape[:2], np.uint8); cv2.fillConvexPoly(m, cv2.convexHull(np.round(np.array(cyl)).astype(np.int32)), 255); mk = m > 0
for ch in range(3):
    cur[..., ch] *= np.median(emp[..., ch][mk]) / max(1.0, np.median(cur[..., ch][mk]))
diff = cv2.GaussianBlur(np.abs(cur - emp).max(axis=2), (5, 5), 0)
cc = cur / (cur.sum(2, keepdims=True) + 1); ce = emp / (emp.sum(2, keepdims=True) + 1)
dch = cv2.GaussianBlur(np.abs(cc - ce).max(axis=2), (5, 5), 0)
up = proj(X0 + 60 * n) - proj(X0); up /= np.linalg.norm(up)
for thr in (0.015, 0.025, 0.035, 0.05):
    bw = ((diff > 28) & mk & (dch > thr)).astype(np.uint8) * 255
    bw = cv2.morphologyEx(cv2.morphologyEx(bw, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    nl, lab, st, _ = cv2.connectedComponentsWithStats(bw)
    if nl < 2:
        print(thr, "nothing"); continue
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA])); ys, xs = np.nonzero(lab == k); pts = np.c_[xs, ys].astype(float)
    sc = (pts - pts.mean(0)) @ up; top = pts[sc >= sc.max() - 1.5].mean(0); base = proj(X0)
    print(f"chroma > {thr}: blob {st[k, cv2.CC_STAT_AREA]} px, top px {np.round(top).tolist()}, base px {np.round(base).tolist()}, top-base along up {((top - base) @ up):.0f} px")
    vis = cv2.imread("calib/main42/tri5/frame_overhead.png"); cs, _ = cv2.findContours((lab == k).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(vis, cs, -1, (0, 255, 255), 1); cv2.circle(vis, tuple(int(v) for v in top), 4, (0, 0, 255), -1)
    b = base.astype(int); cv2.imwrite(f"calib/main42/chroma_{thr}.jpg", vis[b[1] - 110:b[1] + 50, b[0] - 80:b[0] + 80])
