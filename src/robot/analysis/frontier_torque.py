#!/usr/bin/env python3
"""Added shoulder torque along the all-green frontier: static gravity torque of shoulder_lift and elbow_flex with the arm stretched horizontally and a
60 g king in the gripper, for every (dU, dF) on the frontier (generated with make_arm.py --dynamics-only). Output frontier_torque.json.
  python frontier_torque.py --out results/arm_57mm"""
import argparse
import json
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arms"))
import make_arm  # noqa: E402
import torques as TQ  # noqa: E402


def static(du, df, tmp):
    xml, _ = make_arm.build(du, df, name=f"t_{du:g}_{df:g}", out_dir=tmp, dynamics_only=True)
    import xml.etree.ElementTree as ET
    root = ET.fromstring(Path(xml).read_text())
    import pla_masses                                   # the follower's wrist camera: the one source (pla_masses.distal_point_masses)
    pla_masses.add_distal_point_masses(root)
    for b in root.iter("body"):
        if b.get("name") == "gripper":
            pb = ET.SubElement(b, "body", name="payload", pos=TQ.TCP_IN_GRIPPER)
            ET.SubElement(pb, "inertial", pos="0 0 0", mass="0.06", diaginertia="1e-7 1e-7 1e-7")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode")); d = mujoco.MjData(m)
    for j, v in zip(("shoulder_lift", "elbow_flex", "wrist_flex"), (np.pi / 2, -np.pi / 2, 0.0)):
        d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    return {j: abs(float(d.qfrc_bias[m.joint(j).dofadr[0]])) * 1.1 for j in ("shoulder_lift", "elbow_flex")}, float(m.body_mass.sum())


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results/arm_57mm"); a = ap.parse_args()
    out = Path(a.out); F = json.load(open(out / "frontier.json")); R = []
    with tempfile.TemporaryDirectory() as tmp:
        for r in F:
            if not (r["W15_57"] or r["W30_57"] or (r["dU"], r["dF"]) in ((0, 0), (50, 50))):
                continue
            t, mass = static(r["dU"], r["dF"], tmp)
            R.append(dict(dU=r["dU"], dF=r["dF"], W15=r["W15_57"], W30=r["W30_57"], mass_kg=mass, **{k + "_Nm": v for k, v in t.items()}))
    (out / "frontier_torque.json").write_text(json.dumps(R, indent=1))
    print(len(R), "configs")


if __name__ == "__main__":
    main()
