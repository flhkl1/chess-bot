"""Every touch on the overhead photo of the physical board: green ring = the lattice point, dot = where the fixed-jaw tip was (rigid best fit
of all touches), orange = touched while walking a->h, cyan = walking h->a; plus a top-down error map (arrows x3)."""
import sys, json, numpy as np, cv2
exec(open("calib/main42/jawtip.py").read().split("src = sys.argv")[0])
SQ = 42.0
out = [json.loads(l) for l in open("calib/main42/touch_pts.fixed.jsonl")]
FR = np.array([[int(v) for v in r["label"][1:].split(",")] for r in out])
B = np.c_[FR * SQ, np.zeros(len(FR))]
T = np.array([tip(r["q"][:5]) for r in out])
cb, ct = B.mean(0), T.mean(0)
U, S, Vt = np.linalg.svd((B - cb).T @ (T - ct)); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T; t = ct - R @ cb
Pb = (T - t) @ R                                                   # touches in board coordinates (mm)
bm = json.load(open("calib/board_model_long.json"))
o, fd, rd, n = (np.array(bm[k], float) for k in ("origin_mm", "files_dir", "ranks_dir", "normal"))
cam = next(c for c in json.load(open("calib/extrinsics_long.json")) if c["name"] == "overhead")
K = np.array(cam["K"]); Tcr = np.linalg.inv(np.array(cam["T_rc"]))
def px(pb):
    X = o + pb[0] * fd + pb[1] * rd + pb[2] * n; x = K @ (Tcr[:3, :3] @ X + Tcr[:3, 3]); return (x[:2] / x[2])
img = cv2.imread("calib/main42/empty_overhead.png")
img = (img * 0.75).astype(np.uint8)
for k in range(len(B)):
    g = px(B[k]); m = px([Pb[k, 0], Pb[k, 1], 0.0])
    col = (0, 165, 255) if FR[k, 1] % 2 == 0 else (255, 255, 0)
    cv2.circle(img, tuple(int(v) for v in g), 5, (0, 255, 0), 1, cv2.LINE_AA)
    cv2.line(img, tuple(int(v) for v in g), tuple(int(v) for v in m), col, 1, cv2.LINE_AA)
    cv2.circle(img, tuple(int(v) for v in m), 3, col, -1, cv2.LINE_AA)
cv2.putText(img, "green ring = lattice point   orange dot = touched walking a->h   cyan dot = walking h->a", (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
cv2.imwrite("calib/main42/touches_on_board.jpg", img)
ys, xs = np.nonzero(np.ones(img.shape[:2]))
pts = np.array([px(b) for b in B]); x0, y0 = pts.min(0).astype(int) - 40; x1, y1 = pts.max(0).astype(int) + 40
cv2.imwrite("calib/main42/touches_on_board_zoom.jpg", cv2.resize(img[max(0, y0):y1, max(0, x0):x1], None, fx=1.8, fy=1.8, interpolation=cv2.INTER_CUBIC))
# top-down error map, arrows x3
S_ = 3.0; W = 900; sc = (W - 120) / (8 * SQ)
m_ = np.full((W, W, 3), 255, np.uint8)
P = lambda f, r: (int(60 + f * sc), int(W - 60 - r * sc))
for i in range(8):
    for j in range(8):
        if (i + j) % 2 == 0:
            cv2.rectangle(m_, P(i * SQ, j * SQ), P((i + 1) * SQ, (j + 1) * SQ), (215, 225, 235), -1)
for i in range(9):
    cv2.line(m_, P(i * SQ, 0), P(i * SQ, 8 * SQ), (150, 150, 150), 1); cv2.line(m_, P(0, i * SQ), P(8 * SQ, i * SQ), (150, 150, 150), 1)
for i, f in enumerate("abcdefgh"):
    cv2.putText(m_, f, P((i + 0.45) * SQ, -0.6 * SQ), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
    cv2.putText(m_, str(i + 1), P(-0.7 * SQ, (i + 0.4) * SQ), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
for k in range(len(B)):
    col = (0, 120, 255) if FR[k, 1] % 2 == 0 else (200, 140, 0)
    a, b = P(B[k, 0], B[k, 1]), P(B[k, 0] + S_ * (Pb[k, 0] - B[k, 0]), B[k, 1] + S_ * (Pb[k, 1] - B[k, 1]))
    cv2.arrowedLine(m_, a, b, col, 2, cv2.LINE_AA, tipLength=0.25)
    e = np.hypot(*(Pb[k, :2] - B[k, :2])); cv2.putText(m_, f"{e:.0f}", (b[0] + 3, b[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (60, 60, 60), 1)
cv2.putText(m_, "touch error x3 (mm labels): orange = walking a->h, blue = walking h->a", (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
cv2.imwrite("calib/main42/touch_error_map.png", m_)
print("ok")
