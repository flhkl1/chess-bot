#!/usr/bin/env python3
"""Effect of a shoulder gravity-compensation spring (rubber band / constant-force spring from the upper arm to the base).
Idealised: it cancels a fraction f of the STATIC shoulder_lift torque at every pose. Uses the worst poses stored by torques.py.
  python spring.py --out results/arm_57mm"""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

import torques as TQ

ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
out = Path(a.out); R = {}
for tag, arm in (("extended_45", "extended"), ("ext100_57", "ext100"), ("ext125_57", "ext125")):
    p = out / f"torques_{tag}.json"
    if not p.exists():
        continue
    T = json.load(open(p)); w = T["speeds"]["2.0"]; wp = w["worst"]["shoulder_lift"]
    peak = w["joints"]["shoulder_lift"]["peak"]; rms = w["joints"]["shoulder_lift"]["rms"]
    m = TQ.model_with_payload(arm, 0.06 if wp["carried"] else 1e-6); d = mujoco.MjData(m)
    q = np.deg2rad(wp["q_deg"])
    for j, v in zip(TQ.JOINTS, q):
        d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    static = abs(float(d.qfrc_bias[m.joint("shoulder_lift").dofadr[0]])) * 1.1
    R[tag] = dict(peak=peak, rms=rms, static_at_worst=static, **{f"peak_f{int(f*100)}": peak - f * static for f in (0.3, 0.5, 0.7)},
                  **{f"sf12_f{int(f*100)}": TQ.STALL["12V"] / (peak - f * static) for f in (0.0, 0.3, 0.5, 0.7)})
    print(tag, {k: round(v, 2) for k, v in R[tag].items()})
(out / "spring.json").write_text(json.dumps(R, indent=1))
