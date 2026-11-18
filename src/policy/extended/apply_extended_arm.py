#!/usr/bin/env python3
"""Turn a Kripner vla-chess checkout (commit 0990d84d4a39) into its EXTENDED SO-101 twin, in place.

The extended arm (issue #31, PR #34) is the stock chain with the upper arm 116 -> 165 mm and the
forearm 135 -> 185 mm. Everything in vla-chess derives from assets/so101/so101.{urdf,xml}
(arm/so101_kin parses the URDF, the scene loads the MJCF), so this swaps the link offsets, masses and
the two link meshes there (the same numbers as src/robot/arms/so101_extended.*), and re-seeds the places
that bake in stock joint angles (the IK seeds and the READY stance; see PATCHES below).

  python src/policy/extended/apply_extended_arm.py <vla-chess dir> [--arm short|long | --upper-ext dU --fore-ext dF]
        [--cell-mm 57] [--board-x 0.0] [--board-y 0.238]

Parametric for the final configuration (#31/#44): arm link lengths (the elbow and wrist offsets; READY is
re-solved by IK for each), board square size and board centre (= base placement relative to the board: a rail
position is a --board-x/--board-y shift). Caveat: the link meshes and masses are the PR #34 50 mm plates (exact only for 165/185; other lengths keep the
kinematics exact and the plates approximate).
--cell-mm scales the PIECES with the square, as ik_chess.geometry.layout_for does (s = cell / 30.9375 mm): king mesh and
collision parts, mass (s^3), every piece's height/radii/grip profile (resampled to the 5 mm slices the grasp planner
indexes), grasp heights, hover heights (+63 mm * (s-1): the same 32 mm clearance over the crown), the intra-cell offset
bound, the board border and the overhead camera rig (scaled about the board centre). Slab thickness (23.5 mm) and the gripper are physical and stay.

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


def scale_pieces(root: Path, cell_mm: float, board_x: float, board_y: float):
    """Square size + piece scaling (see the module docstring)."""
    t = "chess/task.py"
    patch_text(root, t, "CELL = 0.2475 / N",
               f"CELL = {cell_mm / 1000.0!r}\nPIECE_SCALE = CELL / (0.2475 / 8)   # pieces scale with the square (ik_chess layout_for)")
    patch_text(root, t, "BORDER_LIGHT = 0.003", "BORDER_LIGHT = 0.003 * PIECE_SCALE")
    patch_text(root, t, "BORDER_DARK = 0.0205", "BORDER_DARK = 0.0205 * PIECE_SCALE")
    patch_text(root, t, "OFFSET_MAX_MM = 8.0", "OFFSET_MAX_MM = 8.0 * PIECE_SCALE")
    patch_text(root, t, "HOVER_NEAR_CM = 9.5 ", "HOVER_NEAR_CM = 9.5 + 6.3 * (PIECE_SCALE - 1) ")
    patch_text(root, t, "HOVER_FAR_CM = 12.0 ", "HOVER_FAR_CM = 12.0 + 6.3 * (PIECE_SCALE - 1) ")
    patch_text(root, t, "    return GRASP_Z[typ]", "    return GRASP_Z[typ] * PIECE_SCALE")
    patch_text(root, t, '        _INFO = json.loads((ASSETS / "pieces.json").read_text())',
'''        _INFO = json.loads((ASSETS / "pieces.json").read_text())
        for _p in _INFO.values():
            _prof = np.asarray(_p["radius_by_5mm_slice"], float)
            # slice k covers height 5k mm: new slice k <- old slice k / PIECE_SCALE, radius scaled
            _n = int(np.ceil(len(_prof) * PIECE_SCALE))
            _p["radius_by_5mm_slice"] = [float(PIECE_SCALE * np.interp(k / PIECE_SCALE, np.arange(len(_prof)), _prof))
                                         for k in range(_n)]
            for _k in ("height", "base_radius", "grip_radius", "sim_grip_gap"):
                if _k in _p:
                    _p[_k] *= PIECE_SCALE
            _p["volume"] *= PIECE_SCALE ** 3
            _p["mass"] *= PIECE_SCALE ** 3''')
    # overhead camera: the rig is scaled about the board centre with the board (same view of a bigger board)
    sc_ = cell_mm / 1000.0 / (0.2475 / 8)
    c0, c = (0.0, 0.238), (board_x, board_y)
    t0, la0 = (0.116, 0.031, 0.392), (0.116, 0.220, -0.034)
    fmt = lambda p: "(%.4f, %.4f, %.4f)" % (c[0] + sc_ * (p[0] - c0[0]), c[1] + sc_ * (p[1] - c0[1]), sc_ * p[2])
    patch_text(root, "model.py", '"t": (0.116, 0.031, 0.392),', f'"t": {fmt(t0)},')
    patch_text(root, "model.py", '"look_at": (0.116, 0.220, -0.034),', f'"look_at": {fmt(la0)},')
    sc = "chess/sim/scene.py"
    patch_text(root, sc, 'spec.add_mesh(name="king_mesh", file=str(KING_MESH))',
               'spec.add_mesh(name="king_mesh", file=str(KING_MESH), scale=[T.PIECE_SCALE] * 3)')
    patch_text(root, sc, 'spec.add_mesh(name=f"king_c{i}", file=str(f))',
               'spec.add_mesh(name=f"king_c{i}", file=str(f), scale=[T.PIECE_SCALE] * 3)')
    patch_text(root, sc, "part_vols.append(float(trimesh.load(f).volume))",
               "part_vols.append(float(trimesh.load(f).volume) * T.PIECE_SCALE ** 3)")
    patch_text(root, sc, 'density = float(kd["mass"]) / sum(part_vols)',
               'density = float(kd["mass"]) * T.PIECE_SCALE ** 3 / sum(part_vols)')


PRESETS = {"short": (0.0, 0.0), "long": (49.0, 50.0)}   # (upper, forearm) extension over stock, mm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("vla_chess")
    ap.add_argument("--arm", choices=sorted(PRESETS), default="short",
                    help="short = stock SO-101 (default, no link change); long = the extended arm (placeholder 49/50 mm "
                         "until #31/#44 fixes the final point); or give --upper-ext/--fore-ext")
    ap.add_argument("--upper-ext", type=float, default=None, help="upper-arm extension over stock (mm)")
    ap.add_argument("--fore-ext", type=float, default=None, help="forearm extension over stock (mm)")
    ap.add_argument("--cell-mm", type=float, default=None, help="square size (default: Kripner 30.9375 mm, pieces unscaled)")
    ap.add_argument("--board-x", type=float, default=0.0, help="board centre x (m), base frame")
    ap.add_argument("--board-y", type=float, default=0.238, help="board centre y (m), base frame")
    a = ap.parse_args()
    root = Path(a.vla_chess)
    if (root / MARK).exists():
        print("already applied"); return
    d = root / "assets" / "so101"
    du, df = PRESETS[a.arm]
    du = a.upper_ext if a.upper_ext is not None else du
    df = a.fore_ext if a.fore_ext is not None else df
    a.upper_ext, a.fore_ext = du, df
    stock_arm = (du, df) == (0.0, 0.0)
    if not stock_arm:
        sub(d / "so101.xml", retarget(XML, 116.0 + du, 135.0 + df))
        sub(d / "so101.urdf", retarget(URDF, 116.0 + du, 135.0 + df))
        for f in ("upper_arm_so101_v1_ext50_lp.stl", "under_arm_so101_v1_ext50_lp.stl"):
            shutil.copy(ARMS / f, d / "assets" / f)
    if (a.board_x, a.board_y) != (0.0, 0.238):
        patch_text(root, "chess/task.py", "BOARD_CENTER = (0.0, 0.238)", f"BOARD_CENTER = ({a.board_x!r}, {a.board_y!r})")
    if a.cell_mm is not None:
        scale_pieces(root, a.cell_mm, a.board_x, a.board_y)
    t = None
    if not stock_arm:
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
    print("applied to", root, f"arm +{du:g}/+{df:g} mm", "READY ticks", t)


if __name__ == "__main__":
    main()
