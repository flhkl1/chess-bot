#!/usr/bin/env python3
"""Turn a Kripner vla-chess checkout (commit 0990d84d4a39) into its EXTENDED SO-101 twin, in place.

The extended arm (issue #31, PR #34) is the stock chain with the upper arm 116 -> 165 mm and the
forearm 135 -> 185 mm. Everything in vla-chess derives from assets/so101/so101.{urdf,xml}
(arm/so101_kin parses the URDF, the scene loads the MJCF), so this swaps the link offsets, masses and
the two link meshes there (the same numbers as src/robot/arms/so101_extended.*), and re-seeds the places
that bake in stock joint angles (the IK seeds and the READY stance; see PATCHES below).

  python src/policy/extended/apply_extended_arm.py <vla-chess dir>

Idempotent: a marker file stops a second application.
"""
import argparse
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ARMS = HERE.parents[1] / "robot" / "arms" / "assets"
MARK = ".extended_arm_applied"

# (old, new, expected count). Only numeric tokens: the files differ from the PR #34 variants in formatting.
XML = [
    ('pos="-0.0898471 -0.00838224 0.0184089" mass="0.103" fullinertia="4.08002e-05 0.000147318 0.000142487',
     'pos="-0.113487094 -0.00838224 0.0184089" mass="0.12" fullinertia="4.08002e-05 0.000184818 0.000179987', 1),
    ('pos="-0.0980701 0.00324376 0.0182831" mass="0.104" fullinertia="2.87438e-05 0.000159844 0.00014529',
     'pos="-0.120544549 0.00324376 0.0182831" mass="0.121" fullinertia="2.87438e-05 0.0001976565 0.0001831025', 1),
    ('pos="-0.11257 -0.0155 0.0187"', 'pos="-0.16257 -0.0155 0.0187"', 2),       # elbow servo (visual + collision)
    ('pos="-0.11257 -0.028 ', 'pos="-0.16257 -0.028 ', 1),                       # lower_arm body: +50 mm upper arm
    ('pos="-0.0648499 -0.032 0.018"', 'pos="-0.1148499 -0.032 0.018"', 2),       # wrist motor holder
    ('pos="-0.1224 0.0052 0.0187"', 'pos="-0.1724 0.0052 0.0187"', 2),           # wrist servo
    ('pos="-0.1349 0.0052 ', 'pos="-0.1849 0.0052 ', 1),                         # wrist body: +50 mm forearm
    ('<mesh file="upper_arm_so101_v1.stl"/>', '<mesh name="upper_arm_so101_v1" file="upper_arm_so101_v1_ext50_lp.stl"/>', 1),
    ('<mesh file="under_arm_so101_v1.stl"/>', '<mesh name="under_arm_so101_v1" file="under_arm_so101_v1_ext50_lp.stl"/>', 1),
]
URDF = [
    ('xyz="-0.0898471 -0.00838224 0.0184089"', 'xyz="-0.116992933 -0.00838224 0.0184089"', 1),
    ('xyz="-0.0980701 0.00324376 0.0182831"', 'xyz="-0.12521886 0.00324376 0.0182831"', 1),
    ('iyy="0.000147318"', 'iyy="0.000184818"', 1), ('izz="0.000142487"', 'izz="0.000179987"', 1),
    ('iyy="0.000159844"', 'iyy="0.000197657"', 1), ('izz="0.00014529"', 'izz="0.000183103"', 1),
    ('value="0.103"', 'value="0.12"', 1), ('value="0.104"', 'value="0.121"', 1),
    ('xyz="-0.11257 ', 'xyz="-0.16257 ', 3),                                     # elbow servo x2 + joint
    ('xyz="-0.0648499 -0.032 0.018"', 'xyz="-0.1148499 -0.032 0.018"', 2),
    ('xyz="-0.1224 0.0052 0.0187"', 'xyz="-0.1724 0.0052 0.0187"', 2),
    ('xyz="-0.1349 0.0052 ', 'xyz="-0.1849 0.0052 ', 1),
    ('assets/upper_arm_so101_v1_lp.stl', 'assets/upper_arm_so101_v1_ext50_lp.stl', 1),
    ('assets/under_arm_so101_v1_lp.stl', 'assets/under_arm_so101_v1_ext50_lp.stl', 1),
    ('assets/upper_arm_so101_v1.stl', 'assets/upper_arm_so101_v1_ext50_lp.stl', 1),
    ('assets/under_arm_so101_v1.stl', 'assets/under_arm_so101_v1_ext50_lp.stl', 1),
]


def sub(path: Path, pairs):
    s = path.read_text()
    for old, new, n in pairs:
        if s.count(old) != n:
            sys.exit(f"{path.name}: expected {n} of {old!r}, found {s.count(old)}")
        s = s.replace(old, new)
    path.write_text(s)


# Extra text patches (file, old, new).
# READY: stock READY_TICKS put the extended gripper pointing up and out (TCP z 0.40 m). These ticks are the
# extended arm's IK solution (unchanged pan, roll, gripper) for the SAME fingertip position and approach
# direction as the stock READY, so the wrist camera sees what it saw before (TCP -17, 207, 257 mm).
PATCHES = [
    ("model.py",
     '"wrist_flex": 3129, "wrist_roll": 2046, "gripper": 2128}',
     '"wrist_flex": 2880, "wrist_roll": 2046, "gripper": 2128}'),
    ("model.py", '"shoulder_lift": 1605, "elbow_flex": 1780,', '"shoulder_lift": 1355, "elbow_flex": 2280,'),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("vla_chess")
    root = Path(ap.parse_args().vla_chess)
    if (root / MARK).exists():
        print("already applied"); return
    a = root / "assets" / "so101"
    sub(a / "so101.xml", XML)
    sub(a / "so101.urdf", URDF)
    for f in ("upper_arm_so101_v1_ext50_lp.stl", "under_arm_so101_v1_ext50_lp.stl"):
        shutil.copy(ARMS / f, a / "assets" / f)
    for f, old, new in PATCHES:
        s = (root / f).read_text()
        if s.count(old) != 1:
            sys.exit(f"{f}: expected 1 of {old!r}, found {s.count(old)}")
        (root / f).write_text(s.replace(old, new))
    (root / MARK).write_text("extended SO-101 (165/185 mm)\n")
    print("applied extended arm to", root)


if __name__ == "__main__":
    main()
