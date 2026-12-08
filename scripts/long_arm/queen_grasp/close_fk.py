"""Where the jaw was at a grasp close: FK of the plan (cmd) and of the encoders (meas) at chosen ticks of a run's joints.jsonl,
relative to a square's centre (robot x/y, z over the board top), with each joint's share of the difference, and the gravity-predicted
vs measured load (the trim's load guard).  python close_fk.py JOINTS SQUARE T0 T1 [config]"""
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

jpath, sq, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
cfg = Config.load(sys.argv[5] if len(sys.argv) > 5 else str(ROOT / "calib" / "ik_real_long.json"))
tw = Twin(cfg, load_model(cfg.board_model))
kin, L = tw.kin, tw.L
c = np.asarray(L.square_xy(sq) if hasattr(L, "square_xy") else L.sq_xy(sq), float)[:2]
top = L.top_at(c)
J = [json.loads(x) for x in open(jpath)]
names = ["pan", "lift", "elbow", "flex", "roll"]
rows = [r for r in J if t0 <= r["t"] <= t1]
r = rows[-1]
qc, qm, qs = (np.asarray(r[k][:5], float) for k in ("cmd", "meas", "sent"))
pc, Rc = kin.fk(qc)
pm, Rm = kin.fk(qm)
rel = lambda p: np.r_[(np.asarray(p)[:2] - c) * 1000, (p[2] - top) * 1000]
print(f"t {r['t']:.2f} i {r['i']} phase {r['phase']}  square {sq} centre {np.round(c * 1000, 1).tolist()} top {top * 1000:.1f} mm")
print("TCP plan (cmd) rel", np.round(rel(pc), 1).tolist(), " tilt/yaw", np.round(kin.tilt_yaw_deg(qc), 1).tolist())
print("TCP meas      rel", np.round(rel(pm), 1).tolist(), " tilt/yaw", np.round(kin.tilt_yaw_deg(qm), 1).tolist())
rad = (c - np.asarray(kin.pan_xy, float))
rad /= np.linalg.norm(rad)
tan = np.array([-rad[1], rad[0]])
d = (pm - pc)[:2] * 1000
print(f"meas - plan: {np.round(d, 1).tolist()} mm = radial {d @ rad:+.1f} (+ away from the base), tangential {d @ tan:+.1f} (+ = counter-clockwise), z {(pm - pc)[2] * 1000:+.1f}; reach {np.linalg.norm(pc[:2] - kin.pan_xy) * 1000:.0f} mm")
for j in range(5):
    q = qc.copy()
    q[j] = qm[j]
    p, _ = kin.fk(q)
    dd = (p - pc) * 1000
    print(f"  {names[j]:5s} cmd {np.degrees(qc[j]):7.2f} sent {np.degrees(qs[j]):7.2f} meas {np.degrees(qm[j]):7.2f}  (meas-cmd {np.degrees(qm[j] - qc[j]):+5.2f} deg) -> TCP {np.round(dd, 1).tolist()} mm (radial {dd[:2] @ rad:+.1f}, tangential {dd[:2] @ tan:+.1f})")
ld = [x for x in rows if x.get("load")]
if ld:
    pred = cfg.load_pct_per_nm * tw.sag.gravity_torque(qc)
    meas = np.asarray(ld[-1]["load"][:5], float)
    print("load meas %", meas.tolist(), " gravity-predicted %", np.round(pred, 1).tolist(), " over (|meas|-|pred|)", np.round(np.abs(meas) - np.abs(pred), 1).tolist(), f"(guard {cfg.hold_load_margin_pct})")
