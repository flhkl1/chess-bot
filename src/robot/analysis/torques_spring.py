#!/usr/bin/env python3
"""Pick-and-place servo torques of the long arm WITH the validated shoulder spring (tendon from spring_validate.py), same trajectories as torques.py.
  python src/robot/analysis/torques_spring.py --out results/arm_long          (follower: 60 g king; leader: no payload, same trajectories)
The spring model replaces torques.model_with_payload; mj_inverse includes the tendon force, so qfrc_inverse is what the servo must supply."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "arms"))
import torques as TQ  # noqa: E402
import spring_validate as SV  # noqa: E402
import kin  # noqa: E402


D = 100.0   # pan axis to the playing area, mm: border 50 mm layout (worst case: farthest squares)


def run(spring, w, pairs, A, payload=0.06, arm="ext150"):
    TQ.model_with_payload = lambda arm, p: SV.model(spring, p)
    agg = {j: dict(peak=0.0, rms=0.0) for j in TQ.JOINTS}
    for src, dst in pairs:
        t = TQ.traj_for_pair(arm, A, 57.0, D, src, dst, w, 0.06)
        if t is None:
            continue
        pk, rms, wr, ser = TQ.inverse_dynamics(arm, *t, w, payload_kg=payload)
        for j in TQ.JOINTS:
            agg[j]["peak"] = max(agg[j]["peak"], float(pk[j])); agg[j]["rms"] = max(agg[j]["rms"], float(rms[j]))
    return agg


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_long"); ap.add_argument("--arm", default="ext150"); ap.add_argument("--k", type=float, default=0.0); ap.add_argument("--d", type=float, default=100.0); a = ap.parse_args()
    global D
    D = a.d
    SV.ARM = a.arm
    if a.k > 0:
        SV.K = a.k
    A = kin.Arm(HERE.parent / "arms" / f"so101_{a.arm}.urdf")
    pairs = [((0, 0), (7, 7)), ((3, 7), (4, 0)), ((7, 7), (0, 7)), ((3, 6), (3, 2)), ((0, 7), (7, 7)), ((4, 7), (4, 3))]
    R = {}
    for w in (1.0, 2.0):
        R[str(w)] = {"follower_without_spring": run(False, w, pairs, A, arm=a.arm), "follower_with_spring": run(True, w, pairs, A, arm=a.arm),
                     "leader_without_spring": run(False, w, pairs, A, 1e-6, arm=a.arm), "leader_with_spring": run(True, w, pairs, A, 1e-6, arm=a.arm)}
        for k, v in R[str(w)].items():
            print("w", w, k, {j: (round(x["peak"], 2), round(x["rms"], 2)) for j, x in v.items() if j != "shoulder_pan"}, flush=True)
    Path(a.out).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / "torques_spring.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
