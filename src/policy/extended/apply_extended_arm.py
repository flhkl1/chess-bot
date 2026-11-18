#!/usr/bin/env python3
"""Turn a Kripner vla-chess checkout (commit 0990d84d4a39) into its EXTENDED SO-101 twin, in place.

The extended arm (issue #31, PR #34) is the stock chain with the upper arm 116 -> 165 mm and the
forearm 135 -> 185 mm. Everything in vla-chess derives from assets/so101/so101.{urdf,xml}
(arm/so101_kin parses the URDF, the scene loads the MJCF), so this swaps the link offsets, masses and
the two link meshes there (the same numbers as src/robot/arms/so101_extended.*), and re-seeds the places
that bake in stock joint angles (the IK seeds and the READY stance; see PATCHES below).

  python src/policy/extended/apply_extended_arm.py <vla-chess dir> [--arm short|extended|long | --upper-ext dU --fore-ext dF]
        [--cell-mm 57] [--border-mm 25] [--base-dist-mm 70] [--overhead-json cam.json] [--board-x 0.0] [--board-y 0.238]

Parametric for the final configuration (#31/#44): arm link lengths (the elbow and wrist offsets; READY is
re-solved by IK for each), board square size and board centre (= base placement relative to the board: a rail
position is a --board-x/--board-y shift). Caveat: the link meshes and masses are the PR #34 50 mm plates (exact only for 165/185; other lengths keep the
kinematics exact and the plates approximate).
--cell-mm scales the PIECES with the square, as ik_chess.geometry.layout_for does (s = cell / 30.9375 mm): king mesh and
collision parts, mass (s^3), every piece's height/radii/grip profile (resampled to the 5 mm slices the grasp planner
indexes), grasp heights, hover heights (+63 mm * (s-1): the same 32 mm clearance over the crown), the intra-cell offset
bound, the board border and the overhead camera rig (scaled about the board centre). Slab thickness (23.5 mm) and the gripper are physical and stay.

--border-mm sets the board border (walnut band + 3 mm light strip, as in Kripner's board; his is 23.5 mm), --base-dist-mm the
pan-axis-to-playing-area distance (board centre y = 38.8 mm + dist + 4 cells; overrides --board-y; default: 100 mm, 113 mm for borders over 40 mm, for the long arms), --overhead-json an overhead camera
pose from src/pieces/camera/overhead_pose.py (see place_overhead.py) replacing Kripner's fixed rig.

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

def lerp(a, b, f):
    """Stock value a -> PR #34 (+50 mm) value b, linearly, at f = extension / 50 mm (extrapolates beyond +50)."""
    return a + (b - a) * f


def g(x):
    return f"{x:.9g}"


def arm_pairs(ue: float, fe: float):
    """(xml pairs, urdf pairs) for upper-arm / forearm extensions ue, fe (mm of added elbow / wrist x offset beyond stock;
    +50/+50 = PR #34's extended arm). Numeric tokens only: the files differ from the PR #34 variants in formatting.
    Link mass/inertia/COM are the stock -> +50 mm values extrapolated linearly in the extension (about 0.34 g/mm)."""
    fu, ff = ue / 50.0, fe / 50.0
    xu, xf = ue / 1000.0, fe / 1000.0
    up = dict(m=lerp(0.103, 0.12, fu), iyy=lerp(0.000147318, 0.000184818, fu), izz=lerp(0.000142487, 0.000179987, fu))
    fo = dict(m=lerp(0.104, 0.121, ff), iyy=lerp(0.000159844, 0.0001976565, ff), izz=lerp(0.00014529, 0.0001831025, ff))
    cu_xml, cu_urdf = lerp(-0.0898471, -0.113487094, fu), lerp(-0.0898471, -0.116992933, fu)
    cf_xml, cf_urdf = lerp(-0.0980701, -0.120544549, ff), lerp(-0.0980701, -0.12521886, ff)
    stl_u, stl_f = f"upper_arm_so101_v1_ext{round(ue)}_lp.stl", f"under_arm_so101_v1_ext{round(fe)}_lp.stl"
    xml = [
        ('pos="-0.0898471 -0.00838224 0.0184089" mass="0.103" fullinertia="4.08002e-05 0.000147318 0.000142487',
         f'pos="{g(cu_xml)} -0.00838224 0.0184089" mass="{g(up["m"])}" fullinertia="4.08002e-05 {g(up["iyy"])} {g(up["izz"])}', 1),
        ('pos="-0.0980701 0.00324376 0.0182831" mass="0.104" fullinertia="2.87438e-05 0.000159844 0.00014529',
         f'pos="{g(cf_xml)} 0.00324376 0.0182831" mass="{g(fo["m"])}" fullinertia="2.87438e-05 {g(fo["iyy"])} {g(fo["izz"])}', 1),
        ('pos="-0.11257 -0.0155 0.0187"', f'pos="{g(-0.11257 - xu)} -0.0155 0.0187"', 2),     # elbow servo (visual + collision)
        ('pos="-0.11257 -0.028 ', f'pos="{g(-0.11257 - xu)} -0.028 ', 1),                     # lower_arm body
        ('pos="-0.0648499 -0.032 0.018"', f'pos="{g(-0.0648499 - xf)} -0.032 0.018"', 2),     # wrist motor holder
        ('pos="-0.1224 0.0052 0.0187"', f'pos="{g(-0.1224 - xf)} 0.0052 0.0187"', 2),         # wrist servo
        ('pos="-0.1349 0.0052 ', f'pos="{g(-0.1349 - xf)} 0.0052 ', 1),                       # wrist body
        ('<mesh file="upper_arm_so101_v1.stl"/>', f'<mesh name="upper_arm_so101_v1" file="{stl_u}"/>', 1),
        ('<mesh file="under_arm_so101_v1.stl"/>', f'<mesh name="under_arm_so101_v1" file="{stl_f}"/>', 1),
    ]
    urdf = [
        ('xyz="-0.0898471 -0.00838224 0.0184089"', f'xyz="{g(cu_urdf)} -0.00838224 0.0184089"', 1),
        ('xyz="-0.0980701 0.00324376 0.0182831"', f'xyz="{g(cf_urdf)} 0.00324376 0.0182831"', 1),
        ('iyy="0.000147318"', f'iyy="{g(up["iyy"])}"', 1), ('izz="0.000142487"', f'izz="{g(up["izz"])}"', 1),
        ('iyy="0.000159844"', f'iyy="{g(fo["iyy"])}"', 1), ('izz="0.00014529"', f'izz="{g(fo["izz"])}"', 1),
        ('value="0.103"', f'value="{g(up["m"])}"', 1), ('value="0.104"', f'value="{g(fo["m"])}"', 1),
        ('xyz="-0.11257 ', f'xyz="{g(-0.11257 - xu)} ', 3),                                   # elbow servo x2 + joint
        ('xyz="-0.0648499 -0.032 0.018"', f'xyz="{g(-0.0648499 - xf)} -0.032 0.018"', 2),
        ('xyz="-0.1224 0.0052 0.0187"', f'xyz="{g(-0.1224 - xf)} 0.0052 0.0187"', 2),
        ('xyz="-0.1349 0.0052 ', f'xyz="{g(-0.1349 - xf)} 0.0052 ', 1),
        ('assets/upper_arm_so101_v1_lp.stl', f'assets/{stl_u}', 1),
        ('assets/under_arm_so101_v1_lp.stl', f'assets/{stl_f}', 1),
        ('assets/upper_arm_so101_v1.stl', f'assets/{stl_u}', 1),
        ('assets/under_arm_so101_v1.stl', f'assets/{stl_f}', 1),
    ]
    return xml, urdf


def make_plates(dst_dir: Path, ue: float, fe: float):
    """Link plate meshes for the extensions: PR #44's stretch (src/robot/arms/build_variants.stretch_mesh, the stock
    plates cut at their constant-section middle) when available; else the +50 mm plates (exact only at +50)."""
    arms = ARMS.parent
    sys.path.insert(0, str(arms))
    try:
        import build_variants as BV
        cuts = BV.CUTS
        stretch = BV.stretch_mesh
    except Exception:
        stretch = None
    for stem, ext in (("upper_arm_so101_v1", ue), ("under_arm_so101_v1", fe)):
        dst = dst_dir / f"{stem}_ext{round(ext)}_lp.stl"
        if stretch is not None:
            stretch(ARMS / f"{stem}_lp.stl", dst, cuts[stem], ext / 1000.0)
        else:
            print(f"WARNING: build_variants.stretch_mesh not found; using the +50 mm plate for {stem} (+{ext:g} mm)")
            shutil.copy(ARMS / f"{stem}_ext50_lp.stl", dst)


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
P0, A = np.array(%s), %s
# the stock READY point first; if the shoulder_lift limit rules it out (the lengthened arms need lift < -58 deg there), the smallest
# shift forward/up that solves with >= 2 deg of margin to the limit (same approach direction)
SHIFTS = [(0, 0), (0, .03), (.03, 0), (.03, .03), (.06, 0), (.06, .03), (.09, 0), (.09, .03), (.12, 0), (.12, .06)]
for dy, dz in SHIFTS:
    q, pe, ae = K.ik(P0 + [0, dy, dz], approach=A, q0=J.q_mjcf_from_ticks(M.READY_TICKS),
                     lock_roll=float(J.q_mjcf_from_ticks(M.READY_TICKS)[4]))
    if pe < 1e-3 and ae < 0.03 and q[1] > K.Q_LO[1] + np.radians(2.0):
        break
else:
    raise SystemExit("no READY pose within the lift limit")
t = {m: int(round(2048 + (q[i] - J._CAL.offset[m]) / (2 * np.pi / 4096))) for i, m in enumerate(M.MOTOR_NAMES[:5])}
t["shift_mm"] = [dy * 1000, dz * 1000]
print(json.dumps(t))
"""


def patch_text(root: Path, f: str, old: str, new: str):
    s = (root / f).read_text()
    if s.count(old) != 1:
        sys.exit(f"{f}: expected 1 of {old!r}, found {s.count(old)}")
    (root / f).write_text(s.replace(old, new))


def smooth_expert(root: Path):
    """chess/sim/expert.py: `_chain` interpolates joint-linearly between the planner's waypoints (velocity kinks at every waypoint) and time-warps
    with a smoothstep. Replace the legs by a monotone C1 spline (scipy PCHIP per joint, parametrised by the same per-leg tick counts, so the pacing
    and every waypoint, hence every guarded grasp pose, is unchanged) and time-warp with the quintic minimum-jerk profile."""
    f = "chess/sim/expert.py"
    patch_text(root, f, '''        pts = [self._cur.copy()]
        cur = self._cur
        for goals, rel, speed in legs:
            for goal in goals:
                tgt = np.array([float(goal[m]) for m in NAMES])
                if np.abs(tgt - cur).max() < 1e-9:
                    continue
                n = max(int(np.ceil(np.abs(tgt - cur).max() / rel)),
                        int(np.ceil(np.linalg.norm(self._tcp_of(tgt) - self._tcp_of(cur))
                                    / speed * TICK_HZ)))
                for i in range(1, n + 1):
                    pts.append(cur + (tgt - cur) * (i / n))
                cur = tgt
        self._cur = cur.copy()''', '''        pts = [self._cur.copy()]
        cur = self._cur
        wps, ks = [cur.copy()], [0]
        for goals, rel, speed in legs:
            for goal in goals:
                tgt = np.array([float(goal[m]) for m in NAMES])
                if np.abs(tgt - cur).max() < 1e-9:
                    continue
                n = max(int(np.ceil(np.abs(tgt - cur).max() / rel)),
                        int(np.ceil(np.linalg.norm(self._tcp_of(tgt) - self._tcp_of(cur))
                                    / speed * TICK_HZ)))
                wps.append(tgt.copy())
                ks.append(ks[-1] + n)
                cur = tgt
        if len(wps) > 2:      # smooth: monotone C1 spline through the waypoints (extended-arm generator --smooth)
            from scipy.interpolate import PchipInterpolator
            W, S = np.array(wps), np.arange(ks[-1] + 1)
            P = np.stack([PchipInterpolator(ks, W[:, j])(S) for j in range(W.shape[1])], 1)
            pts = [r.copy() for r in P]
        else:
            for i in range(1, ks[-1] + 1):
                pts.append(wps[0] + (wps[-1] - wps[0]) * (i / ks[-1])) if ks[-1] else None
        self._cur = cur.copy()''')
    patch_text(root, f, 'def _chain(self, legs, settle_ticks: int = 0, ease: str = "smooth"):', 'def _chain(self, legs, settle_ticks: int = 0, ease: str = "minjerk"):')


def re_patch(root: Path, f: str, pattern: str, new: str):
    s = (root / f).read_text()
    s2, n = re.subn(pattern, new, s)
    if n != 1:
        sys.exit(f"{f}: expected 1 match of {pattern!r}, found {n}")
    (root / f).write_text(s2)


def set_overhead(root: Path, t: str, look_at: str):
    m = (root / "model.py").read_text()
    m2, n1 = re.subn(r'"t": \(0\.116, 0\.031, 0\.392\),|"t": \([-0-9., ]+\),(?=\s*\n\s*"look_at": \(0\.2137)', f'"t": {t},', m, count=1)
    m2, n2 = re.subn(r'"look_at": \(0\.116, 0\.220, -0\.034\),|"look_at": \(0\.2137[-0-9., ]*\),', f'"look_at": {look_at},', m2, count=1)
    if (n1, n2) != (1, 1):
        sys.exit(f"model.py: overhead camera lines not found ({n1}, {n2})")
    (root / "model.py").write_text(m2)


def scale_pieces(root: Path, cell_mm: float, board_x: float, board_y: float, overhead: bool = True, piece_scale: float | None = None):
    """Square size + piece scaling (see the module docstring)."""
    t = "chess/task.py"
    psc = "CELL / (0.2475 / 8)" if piece_scale is None else repr(float(piece_scale))
    patch_text(root, t, "CELL = 0.2475 / N",
               f"CELL = {cell_mm / 1000.0!r}\nPIECE_SCALE = {psc}   # pieces scale with the square (ik_chess layout_for) unless --piece-scale is given")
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
    if overhead:
        patch_text(root, "model.py", '"t": (0.116, 0.031, 0.392),', f'"t": {fmt(t0)},')
        patch_text(root, "model.py", '"look_at": (0.116, 0.220, -0.034),', f'"look_at": {fmt(la0)},')
    # the validation metric "fingertip within low_m (5 cm) of the board" (policy/core.py val_action_error): the grasp height scales with the pieces
    # (1.84x at 57 mm squares -> the fingertip never gets within 5 cm: n_low = 0 of 12800, tcp_mm_low = nan), so the threshold scales too
    patch_text(root, "policy/core.py", "low_m: float = 0.05, seed: int = 0) -> dict:", f"low_m: float = {0.05 * (cell_mm / 1000.0 / (0.2475 / 8) if piece_scale is None else piece_scale):.5f}, seed: int = 0) -> dict:")
    sc = "chess/sim/scene.py"
    patch_text(root, sc, 'spec.add_mesh(name="king_mesh", file=str(KING_MESH))',
               'spec.add_mesh(name="king_mesh", file=str(KING_MESH), scale=[T.PIECE_SCALE] * 3)')
    patch_text(root, sc, 'spec.add_mesh(name=f"king_c{i}", file=str(f))',
               'spec.add_mesh(name=f"king_c{i}", file=str(f), scale=[T.PIECE_SCALE] * 3)')
    patch_text(root, sc, "part_vols.append(float(trimesh.load(f).volume))",
               "part_vols.append(float(trimesh.load(f).volume) * T.PIECE_SCALE ** 3)")
    patch_text(root, sc, 'density = float(kd["mass"]) / sum(part_vols)',
               'density = float(kd["mass"]) * T.PIECE_SCALE ** 3 / sum(part_vols)')


def recommended_gap_mm(border_mm: float) -> float:
    """Pan axis to the playing area (mm) for the long arms: arm-choice layout.recommended_gap (#52/#53): 100 mm up to a 40 mm border, 113 mm for
    41-51 mm (>= max(100, border + 50 + margin)). Smaller gaps slacken the shoulder spring on rank 1, flip the shoulder torque sign, and fail the
    kings next to the base. In the sim the shoulder housing clears the 23.5 mm slab at the gap by > 5 mm for any border."""
    return 100.0 if border_mm <= 40.0 else 113.0
PRESETS = {"short": (0.0, 0.0), "extended": (50.0, 50.0), "long125": (125.0, 125.0), "long150": (150.0, 150.0), "long": (140.0, 150.0)}   # (upper, forearm) elbow/wrist x-offset extension over stock, mm (src/robot/arms/make_arm.py presets)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("vla_chess")
    ap.add_argument("--arm", choices=sorted(PRESETS), default="short",
                    help="short = stock SO-101 (default); extended = +50/+50 mm (PR #34); long = +140/+150 mm, the FINAL "
                         "57 mm all-green arm (#52; long150 / long125 = earlier candidates); or give --upper-ext/--fore-ext (mm of added elbow/wrist x offset)")
    ap.add_argument("--upper-ext", type=float, default=None, help="upper-arm extension over stock (mm)")
    ap.add_argument("--fore-ext", type=float, default=None, help="forearm extension over stock (mm)")
    ap.add_argument("--cell-mm", type=float, default=None, help="square size (default: Kripner 30.9375 mm, pieces unscaled)")
    ap.add_argument("--piece-scale", type=float, default=None,
                    help="piece scale relative to Kripner's 63 mm king; default = cell/30.9375 (1.84 at 57 mm: a 116 mm king, 22%% over FIDE). "
                         "FIDE-like kings of 85-105 mm on a 57 mm board are 1.35-1.67")
    ap.add_argument("--border-mm", type=float, default=None, help="board border width (mm); default Kripner's 23.5")
    ap.add_argument("--base-dist-mm", type=float, default=None,
                    help="pan axis to the playing area's near edge (mm); sets --board-y = 0.0388 + dist + 4 cells")
    ap.add_argument("--overhead-json", default=None, help="overhead_pose() output (place_overhead.py) for the overhead camera")
    ap.add_argument("--lift-limit-deg", type=float, nargs=2, default=None, metavar=("LO", "HI"),
                    help="clip shoulder_lift to [LO, HI] deg in the IK and the sim joint range (default -58 100 for the lengthened "
                         "arms: the printed spring post behind the shoulder; PR #52 VERIFICATION.md; none for short)")
    ap.add_argument("--smooth", action="store_true",
                    help="smooth expert: C1 monotone (PCHIP) splines through the planner's waypoints instead of joint-linear legs, and minimum-jerk "
                         "(quintic) timing instead of smoothstep, like the user's reference sim (Bezier arcs, mj()); off = Kripner's expert")
    ap.add_argument("--ready-joints", type=float, nargs=5, default=None, metavar=("PAN", "LIFT", "ELBOW", "WFLEX", "ROLL"),
                    help="start/end pose of every demo as model radians (so101_kin convention) instead of the re-solved READY stance, e.g. the "
                         "IK agent's imaging pose (ik_chess assets/imaging_poses.json): -1.9 -0.9 -1.5 -1.5 0.0 keeps the arm out of the overhead view")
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
        xml_pairs, urdf_pairs = arm_pairs(du, df)
        sub(d / "so101.xml", xml_pairs)
        sub(d / "so101.urdf", urdf_pairs)
        make_plates(d / "assets", du, df)
    cell = (a.cell_mm or 30.9375) / 1000.0
    if a.base_dist_mm is None and a.border_mm is not None and a.arm in ("long", "long150", "long125", "extended"):
        a.base_dist_mm = recommended_gap_mm(a.border_mm)
    if a.base_dist_mm is not None:
        a.board_y = 0.0388353 + a.base_dist_mm / 1000.0 + 4 * cell
    if (a.board_x, a.board_y) != (0.0, 0.238):
        patch_text(root, "chess/task.py", "BOARD_CENTER = (0.0, 0.238)", f"BOARD_CENTER = ({a.board_x!r}, {a.board_y!r})")
    if (a.board_x, a.board_y) != (0.0, 0.238):
        # the scene and the planner place the board from chess/sim/board_pose.json (T_base_board, center_m), NOT from T.BOARD_CENTER:
        # without this the board stays at y = 0.238 (inside the long arm's base for a 57 mm board) and the pan joint is blocked by the slab
        bp = root / "chess" / "sim" / "board_pose.json"
        d = json.loads(bp.read_text())
        d["T_base_board"][0][3], d["T_base_board"][1][3] = a.board_x, a.board_y
        d["center_m"][0], d["center_m"][1] = a.board_x, a.board_y
        bp.write_text(json.dumps(d, indent=1))
    if a.cell_mm is not None:
        scale_pieces(root, a.cell_mm, a.board_x, a.board_y, overhead=a.overhead_json is None, piece_scale=a.piece_scale)
    if a.border_mm is not None:
        # narrow borders (< ~16 mm): the 110 px coordinate glyphs overhang the texture; clip them instead of crashing
        patch_text(root, "chess/board_tex.py",
                   "        roi = tex[r0:r0 + sz, c0:c0 + sz]\n        m = patch.max(axis=2) > 0\n        roi[m] = patch[m]",
                   "        ra, ca = max(r0, 0), max(c0, 0)\n        rb, cb = min(r0 + sz, tex.shape[0]), min(c0 + sz, tex.shape[1])\n"
                   "        roi = tex[ra:rb, ca:cb]\n        patch = patch[ra - r0:rb - r0, ca - c0:cb - c0]\n"
                   "        m = patch.max(axis=2) > 0\n        roi[m] = patch[m]")
        b = a.border_mm / 1000.0
        light = min(0.003 * cell / 0.0309375, b / 4)
        patch_text(root, "chess/task.py", "BORDER_LIGHT = 0.003", f"BORDER_LIGHT = {light!r}") if a.cell_mm is None else \
            re_patch(root, "chess/task.py", r"BORDER_LIGHT = 0\.003 \* PIECE_SCALE", f"BORDER_LIGHT = {light!r}")
        patch_text(root, "chess/task.py", "BORDER_DARK = 0.0205", f"BORDER_DARK = {b - light!r}") if a.cell_mm is None else \
            re_patch(root, "chess/task.py", r"BORDER_DARK = 0\.0205 \* PIECE_SCALE", f"BORDER_DARK = {b - light!r}")
    if a.overhead_json is not None:
        cam = json.load(open(a.overhead_json))
        # overhead_pose works in mm with the pan axis at the origin; vla-chess world has the pan axis at y = 38.8353 mm
        fx = lambda p: "(%.4f, %.4f, %.4f)" % (p[0] / 1000.0 + a.board_x, p[1] / 1000.0 + 0.0388353, p[2] / 1000.0)
        set_overhead(root, fx(cam["eye_mm"]), fx(cam["look_at_mm"]))
    lo_hi = a.lift_limit_deg if a.lift_limit_deg is not None else (None if stock_arm else (-58.0, 100.0))
    if lo_hi is not None:
        a.lift_limit_deg = list(lo_hi)
        patch_text(root, "arm/so101_kin.py", "GRIP_LO, GRIP_HI = _JOINTS[\"gripper\"][\"range\"]",
                   "GRIP_LO, GRIP_HI = _JOINTS[\"gripper\"][\"range\"]\n"
                   f"Q_LO[1] = max(Q_LO[1], np.radians({lo_hi[0]!r}))   # shoulder_lift soft limit (spring post), extended-arm generator\n"
                   f"Q_HI[1] = min(Q_HI[1], np.radians({lo_hi[1]!r}))")
    if a.smooth:
        smooth_expert(root)
    t = None
    if not stock_arm:
        out = subprocess.run([sys.executable, "-I", "-c", SOLVE % (READY_P, READY_A)], cwd=root,
                             capture_output=True, text=True, env={"PYTHONPATH": str(root)})
        if out.returncode:
            sys.exit("READY solve failed:\n" + out.stderr[-800:])
        t = json.loads(out.stdout.strip().splitlines()[-1])
        a.ready_shift_mm = t.pop("shift_mm")
        m = (root / "model.py").read_text()
        m2 = re.sub(r'READY_TICKS = \{[^}]*\}',
                    'READY_TICKS = {"shoulder_pan": 1980, "shoulder_lift": %d, "elbow_flex": %d,\n               "wrist_flex": %d, "wrist_roll": 2046, "gripper": 2128}'
                    % (t["shoulder_lift"], t["elbow_flex"], t["wrist_flex"]), m, count=1)
        assert m2 != m
        (root / "model.py").write_text(m2)
    if a.ready_joints is not None:
        import math
        off = [0.0, 0.0, 0.0, 0.0, (-2.74385 + 2.84121) / 2.0]           # model.JOINTS range midpoints (zero of the model radians)
        tk = [int(round(2048 + (q - o) * 4096 / (2 * math.pi))) for q, o in zip(a.ready_joints, off)]
        m = (root / "model.py").read_text()
        m2 = re.sub(r'READY_TICKS = \{[^}]*\}',
                    'READY_TICKS = {"shoulder_pan": %d, "shoulder_lift": %d, "elbow_flex": %d,\n               "wrist_flex": %d, "wrist_roll": %d, "gripper": 2128}' % tuple(tk), m, count=1)
        assert m2 != m
        (root / "model.py").write_text(m2)
        print("READY replaced by the given joints, ticks", tk)
    (root / MARK).write_text(json.dumps(vars(a)) + "\n")
    print("applied to", root, f"arm +{du:g}/+{df:g} mm", "READY ticks", t)


if __name__ == "__main__":
    main()
