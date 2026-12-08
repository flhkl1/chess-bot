"""A pick-and-place run: the jaw axis j (piece -> fixed pad) at the close and at the release, the landing direction in that frame, and the
TCP's horizontal acceleration along j and along the pads (n) during the carry (from the measured joints, 50 Hz, smoothed).
python carry_axes.py RUN_DIR FROM TO [landing_dx_mm landing_dy_mm (robot frame)]"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess"))
from real import paths  # noqa: E402,F401
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.twin import Twin  # noqa: E402

run, fr, to = sys.argv[1], sys.argv[2], sys.argv[3]
land = np.array([float(sys.argv[4]), float(sys.argv[5])]) if len(sys.argv) > 5 else None
cfg = Config.load(str(ROOT / "calib" / "ik_real_long.json"))
tw = Twin(cfg, load_model(cfg.board_model))
kin, L = tw.kin, tw.L
J = [json.loads(x) for x in open(Path(run) / "joints.jsonl")]
close = [r for r in J if r["phase"] == "close"][0]
rel = [r for r in J if r["phase"] == "release"][0]


def jaw_axis(q):
    _, R = kin.fk(np.asarray(q[:5], float))
    tilt, yaw = kin.tilt_yaw_deg(np.asarray(q[:5], float))          # (deg, rad)
    return np.array([np.cos(yaw), np.sin(yaw)]), tilt, float(np.degrees(yaw))


for name, r in (("close", close), ("release", rel)):
    j, tilt, yaw = jaw_axis(r["cmd"])
    p, _ = kin.fk(np.asarray(r["cmd"][:5], float))
    print(f"{name}: t {r['t']:.2f} jaw heading {yaw:.1f} deg (j = {np.round(j, 3).tolist()}), tilt {tilt:.1f}, TCP {np.round(p * 1000, 1).tolist()}")
    if name == "release" and land is not None:
        n = np.array([-j[1], j[0]])
        print(f"  landing {land.tolist()} mm: along j (toward the fixed pad) {land @ j:+.1f}, along the pads (n = j rotated +90) {land @ n:+.1f}")
fd, rd = np.asarray(L.files_dir, float)[:2] if hasattr(L, "files_dir") else None, None
seg, seen = [], set()
for r in J:                                  # one sample per plan tick (the log has two rows per tick)
    if close["t"] <= r["t"] <= rel["t"] and r["i"] not in seen:
        seen.add(r["i"])
        seg.append(r)
t = np.array([r["t"] for r in seg])
P = np.array([kin.fk(np.asarray(r["meas"][:5], float))[0] for r in seg])
Pc = np.array([kin.fk(np.asarray(r["cmd"][:5], float))[0] for r in seg])
Y = np.array([jaw_axis(r["meas"])[2] for r in seg])
for lab, PP in (("meas", P), ("cmd", Pc)):
    tu, idx = np.unique(t, return_index=True)
    X = PP[idx]
    tg = np.arange(tu[0], tu[-1], 0.02)
    Xg = np.stack([np.interp(tg, tu, X[:, k]) for k in range(3)], 1)
    k = np.ones(9) / 9                     # 0.18 s boxcar: the command steps per tick
    Xs = np.stack([np.convolve(Xg[:, i], k, mode="same") for i in range(3)], 1)
    V = np.gradient(Xs, 0.02, axis=0)
    V = np.stack([np.convolve(V[:, i], k, mode="same") for i in range(3)], 1)
    A = np.gradient(V, 0.02, axis=0)
    yg = np.interp(tg, tu, Y[idx])
    jj = np.stack([np.cos(np.radians(yg)), np.sin(np.radians(yg))], 1)
    nn = np.stack([-jj[:, 1], jj[:, 0]], 1)
    aj = (A[:, :2] * jj).sum(1)
    an = (A[:, :2] * nn).sum(1)
    sl = slice(10, -10)
    print(f"{lab}: peak |a| along j {np.abs(aj[sl]).max():.2f} m/s^2, along the pads {np.abs(an[sl]).max():.2f} m/s^2, vertical {np.abs(A[sl, 2]).max():.2f}; peak speed {np.linalg.norm(V[sl], axis=1).max():.3f} m/s; "
          f"jaw heading turns {np.ptp(yg):.1f} deg (peak rate {np.abs(np.gradient(yg, 0.02))[sl].max():.0f} deg/s)")
