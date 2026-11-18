#!/usr/bin/env python3
"""Turn a Kripner vla-chess checkout (commit 0990d84d4a39) into its EXTENDED SO-101 twin, in place.

The extended arm (issue #31, PR #34) is the stock chain with the upper arm 116 -> 165 mm and the
forearm 135 -> 185 mm. Everything in vla-chess derives from assets/so101/so101.{urdf,xml}
(arm/so101_kin parses the URDF, the scene loads the MJCF), so this swaps the link offsets, masses and
the two link meshes there (the same numbers as src/robot/arms/so101_extended.*), and re-seeds the places
that bake in stock joint angles (the IK seeds and the READY stance; see PATCHES below).

  python src/policy/extended/apply_extended_arm.py <vla-chess dir> [--upper-mm 165] [--fore-mm 185]
        [--cell-mm 30.9] [--board-x 0.0] [--board-y 0.238]

Parametric for the final configuration (#31/#44): arm link lengths (the elbow and wrist offsets; READY is
re-solved by IK for each), board square size and board centre (= base placement relative to the board: a rail
position is a --board-x/--board-y shift). Caveats: the link meshes and masses are the PR #34 50 mm plates (exact
only for 165/185; other lengths keep the kinematics exact and the plates approximate); the CHESS PIECES ARE NOT
SCALED with --cell-mm (the 30.9 mm king stays 30.9 mm-board sized), so a bigger board here tests reach only.

Idempotent: a marker file stops a second application.
"""
import argparse
import json
import re
import shutil
import subprocess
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


def retarget(pairs, upper_mm, fore_mm):
    """The pairs above are written for +50/+50 mm; rewrite the x offsets for other lengths."""
    du, df = (upper_mm - 165.0) / 1000.0, (fore_mm - 185.0) / 1000.0   # relative to the +50/+50 numbers
    out = []
    for old, new, n in pairs:
        new = re.sub(r"-0\.16257", lambda m: f"-{0.16257 + du:.7g}", new)
        new = re.sub(r"-0\.1148499", lambda m: f"-{0.1148499 + df:.7g}", new)
        new = re.sub(r"-0\.1724", lambda m: f"-{0.1724 + df:.7g}", new)
        new = re.sub(r"-0\.1849", lambda m: f"-{0.1849 + df:.7g}", new)
        out.append((old, new, n))
    return out


def sub(path: Path, pairs):
    s = path.read_text()
    for old, new, n in pairs:
        if s.count(old) != n:
            sys.exit(f"{path.name}: expected {n} of {old!r}, found {s.count(old)}")
        s = s.replace(old, new)
    path.write_text(s)


# Stock READY: fingertip (-17.2, 207.1, 257.0) mm, approach (-0.0878, 0.8386, -0.5376). For another arm the READY joint
# angles are re-solved (IK) to the same fingertip point and approach, so the wrist camera starts with the same view
# (the stock angles hold the extended gripper pointing up and out, TCP z 0.40 m). Pan, roll, gripper unchanged.
READY_P = [-0.017243081557179237, 0.2071022972140255, 0.2570485559676616]
READY_A = [-0.08780696499903895, 0.8386275816364236, -0.5375813577648506]
SOLVE = """
import sys, json, numpy as np
sys.path.insert(0, '.')
from arm import so101_kin as K, mapping as J
import model as M
q, pe, ae = K.ik(np.array(%s), approach=%s, q0=J.q_mjcf_from_ticks(M.READY_TICKS))
assert pe < 1e-3 and ae < 0.02, (pe, ae)
t = {m: int(round(2048 + (q[i] - J._CAL.offset[m]) / (2 * np.pi / 4096))) for i, m in enumerate(M.MOTOR_NAMES[:5])}
print(json.dumps(t))
"""


def patch_text(root: Path, f: str, old: str, new: str):
    s = (root / f).read_text()
    if s.count(old) != 1:
        sys.exit(f"{f}: expected 1 of {old!r}, found {s.count(old)}")
    (root / f).write_text(s.replace(old, new))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("vla_chess")
    ap.add_argument("--upper-mm", type=float, default=165.0)
    ap.add_argument("--fore-mm", type=float, default=185.0)
    ap.add_argument("--cell-mm", type=float, default=30.9)
    ap.add_argument("--board-x", type=float, default=0.0, help="board centre x (m), base frame")
    ap.add_argument("--board-y", type=float, default=0.238, help="board centre y (m), base frame")
    a = ap.parse_args()
    root = Path(a.vla_chess)
    if (root / MARK).exists():
        print("already applied"); return
    d = root / "assets" / "so101"
    sub(d / "so101.xml", retarget(XML, a.upper_mm, a.fore_mm))
    sub(d / "so101.urdf", retarget(URDF, a.upper_mm, a.fore_mm))
    for f in ("upper_arm_so101_v1_ext50_lp.stl", "under_arm_so101_v1_ext50_lp.stl"):
        shutil.copy(ARMS / f, d / "assets" / f)
    if (a.cell_mm, a.board_x, a.board_y) != (30.9, 0.0, 0.238):
        patch_text(root, "chess/task.py", "CELL = 0.2475 / N", f"CELL = {a.cell_mm / 1000.0!r}")
        patch_text(root, "chess/task.py", "BOARD_CENTER = (0.0, 0.238)", f"BOARD_CENTER = ({a.board_x!r}, {a.board_y!r})")
    out = subprocess.run([sys.executable, "-I", "-c", SOLVE % (READY_P, READY_A)], cwd=root,
                         capture_output=True, text=True, env={"PYTHONPATH": str(root)})
    if out.returncode:
        sys.exit("READY solve failed:\n" + out.stderr[-800:])
    t = json.loads(out.stdout.strip().splitlines()[-1])
    m = (root / "model.py").read_text()
    m2 = re.sub(r'READY_TICKS = \{[^}]*\}',
                'READY_TICKS = {"shoulder_pan": 1980, "shoulder_lift": %d, "elbow_flex": %d,\n               "wrist_flex": %d, "wrist_roll": 2046, "gripper": 2128}'
                % (t["shoulder_lift"], t["elbow_flex"], t["wrist_flex"]), m, count=1)
    assert m2 != m
    (root / "model.py").write_text(m2)
    (root / MARK).write_text(json.dumps(vars(a)) + "\n")
    print("applied to", root, "READY ticks", t)


if __name__ == "__main__":
    main()
