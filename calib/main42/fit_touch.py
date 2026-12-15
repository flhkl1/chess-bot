"""Fit the board to Andrew's fixed-jaw touches (main 2026-12-05). Input: calib/main42/touch_pts.jsonl (joints per named point).
  e4      = the centre of e4;   e4/f5 = the point between them (diagonal neighbours: their shared corner; side neighbours: the edge middle)
The fixed jaw's tip (lowest point of its mesh at the recorded joints) is the touched point. Rigid 3D fit (rotation + translation, the
board's own tilt included) of the board points onto the tips; residuals per point; with --write: the board model (old one kept as
calib/main42/board_model_long.pretouch.json) and the camera extrinsics moved with it (the cameras stay fixed to the board)."""
import sys, json, math, shutil, numpy as np
from pathlib import Path
sys.path.insert(0, "ik_chess")
exec(open("calib/main42/jawtip.py").read().split("src = sys.argv")[0])          # tw, tip(q5)
SQ = 42.0
def board_pt(lab):
    if lab.startswith("L"):
        f, r = map(int, lab[1:].split(","))
        return np.array([f, r], float) * SQ
    parts = lab.lower().split("/")
    fr = [("abcdefgh".index(p[0]), int(p[1]) - 1) for p in parts]
    if len(fr) == 1:
        return np.array([fr[0][0] + 0.5, fr[0][1] + 0.5]) * SQ
    (f1, r1), (f2, r2) = fr
    return np.array([(f1 + f2 + 1) / 2.0, (r1 + r2 + 1) / 2.0]) * SQ
SRC = next((a for a in sys.argv[1:] if not a.startswith("--")), "calib/main42/touch_pts.jsonl")
rows = [json.loads(l) for l in open(SRC) if l.strip()]
labs, B, T = [], [], []
for r in rows:
    try:
        b = board_pt(r["label"])
    except Exception:
        print("skipped (name not understood):", r["label"]); continue
    labs.append(r["label"]); B.append([b[0], b[1], 0.0]); T.append(tip(r["q"][:5]))
B, T = np.array(B), np.array(T)
print(f"{len(labs)} touches")
cb, ct = B.mean(0), T.mean(0)
U, S, Vt = np.linalg.svd((B - cb).T @ (T - ct))
D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T; t = ct - R @ cb
res = T - (B @ R.T + t)
for l, rr in zip(labs, res):
    print(f"  {l:>6}: residual x {rr[0]:+5.1f}  y {rr[1]:+5.1f}  z {rr[2]:+5.1f}  |xy| {np.hypot(rr[0], rr[1]):4.1f} mm")
e = np.hypot(res[:, 0], res[:, 1])
print(f"xy residual: rms {np.sqrt((e ** 2).mean()):.1f} mm, max {e.max():.1f} mm; z residual rms {np.sqrt((res[:, 2] ** 2).mean()):.1f} mm")
fd, rd, n = R[:, 0], R[:, 1], R[:, 2]
yaw = math.degrees(math.atan2(fd[1], fd[0])); tilt = math.degrees(math.acos(min(1.0, abs(n[2]))))
P = lambda f, r: (R @ np.array([f * SQ, r * SQ, 0.0]) + t)
print(f"board: yaw {yaw:.2f} deg, tilt {tilt:.2f} deg, centre ({P(4, 4)[0]:.1f}, {P(4, 4)[1]:.1f}, {P(4, 4)[2]:.1f}) mm, "
      f"a1 corner ({P(0, 0)[0]:.1f}, {P(0, 0)[1]:.1f}), e5 centre ({P(4.5, 4.5)[0]:.1f}, {P(4.5, 4.5)[1]:.1f}, {P(4.5, 4.5)[2]:.1f})")
if "--write" in sys.argv:
    p = Path("calib/board_model_long.json"); cur = json.loads(p.read_text())
    shutil.copy(p, "calib/main42/board_model_long.pretouch.json")
    new = dict(cur)
    new.update(corners_mm={"a1": P(0, 0).tolist(), "h1": P(8, 0).tolist(), "h8": P(8, 8).tolist(), "a8": P(0, 8).tolist()},
               square_mm=SQ, top_surface_z_mm=float(P(4, 4)[2]), normal=(n if n[2] > 0 else -n).tolist(), yaw_deg=yaw,
               center_mm=P(4, 4).tolist(), origin_mm=P(0, 0).tolist(), files_dir=fd.tolist(), ranks_dir=rd.tolist(),
               method=f"fixed_jaw_touches_main42 ({len(labs)} points, xy rms {np.sqrt((e ** 2).mean()):.1f} mm)")
    def Tm(m):
        x = np.eye(4); x[:3, :3] = np.c_[np.array(m["files_dir"]), np.array(m["ranks_dir"]), np.array(m["normal"])]; x[:3, 3] = m["origin_mm"]; return x
    ex_p = Path("calib/extrinsics_long.json"); shutil.copy(ex_p, "calib/main42/extrinsics_long.pretouch.json")
    ex = json.loads(ex_p.read_text())
    for c in ex:
        c["T_rc"] = (Tm(new) @ np.linalg.inv(Tm(cur)) @ np.array(c["T_rc"])).tolist()
    p.write_text(json.dumps(new, indent=1) + "\n"); ex_p.write_text(json.dumps(ex, indent=1) + "\n")
    print("written: calib/board_model_long.json + calib/extrinsics_long.json (old: calib/main42/*.pretouch.json)")
