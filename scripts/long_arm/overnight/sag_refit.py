"""(Run from the rig checkout: sag_refit.py [holds.json] [--old-residual FILE].) The go_home floor's height correction on the CORRECTED board model, from Jack's 14 ruler holds: real tip height vs FK tip height."""
import json, sys
import numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.twin import Twin
from real.boardlayout import load_model
cfg = Config.load("calib/ik_real_long.json")
tw = Twin(cfg, load_model(cfg.board_model))
kin, L = tw.kin, tw.L
args = [a for a in sys.argv[1:] if not a.startswith("--")]
holds = json.load(open(args[0] if args else "results/night_20261207/fit/holds_input.json"))      # the 14 ruler holds, with their joints
# The holds' joints are MODEL angles under the joint residual live when they were recorded (JointBridge.to_kripner: model = servo + residual).
# After the residual changes, the same servo reading is model angle q + (new - old): --old-residual FILE converts them (12-07, flat_top set).
dres = np.zeros(5)
if "--old-residual" in sys.argv:
    ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
    old_r, new_r = json.load(open(sys.argv[sys.argv.index("--old-residual") + 1])), json.load(open(cfg.joint_residual))
    dres = np.radians([float(new_r.get(m, 0.0)) - float(old_r.get(m, 0.0)) for m in ARM])
    print("joint residual change (deg):", np.round(np.degrees(dres), 3).tolist())
r_, d_ = [], []
for h in holds:
    if h["gap_mm"] is None:
        continue
    q = np.asarray(h["q"], float)
    q[:5] += dres
    p, R = kin.fk(q[:5])
    tip = np.asarray(p) + (-R[:, 2]) * 0.0063                      # the closed-jaw tip, 6.3 mm along the approach axis
    z_fk = (tip[2] - L.top_at(tip[:2])) * 1000                      # FK tip height over the corrected model's top (scene frame; the model's tilt is in the scene)
    r = float(np.linalg.norm(tip[:2] - kin.pan_xy))
    r_.append(r); d_.append(z_fk - h["gap_mm"])                      # + = the real tip is LOWER than FK says (a sag)
    print(f"{h['name']:34s} r {r*1000:4.0f} mm  FK tip {z_fk:6.1f}  real {h['gap_mm']:5.1f}  -> FK - real {z_fk - h['gap_mm']:+5.1f} mm")
r_, d_ = np.array(r_), np.array(d_)
A = np.c_[np.ones_like(r_), (r_ / 0.436) ** 2]
(a, c), *_ = np.linalg.lstsq(A, d_, rcond=None)
res = d_ - A @ [a, c]
print(f"\nfit: FK - real = {a:+.1f} mm {c:+.1f} mm x (reach/0.436 m)^2   residual {np.sqrt(np.mean(res**2)):.1f} mm rms, max {np.abs(res).max():.1f}")
print(f"=> at reach 0.30 m {a + c*(0.30/0.436)**2:+.1f}, 0.45 m {a + c*(0.45/0.436)**2:+.1f}, 0.60 m {a + c*(0.60/0.436)**2:+.1f} mm")
