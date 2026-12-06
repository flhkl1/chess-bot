"""Shared constants and frames for the structural verification (issue #53).

Units in the FE world: mm, N, N.mm, MPa (N/mm^2), tonne/mm^3 for density.  MuJoCo world: SI.
Print frame of a link = the frame of the STL in hardware/so101_extended_print/stl/long_arm/ (z = build direction, the plate lies flat;
the joint axes run along print y).  `to_print(link)` maps MuJoCo body-frame coordinates (m) of that link to its print frame (mm); it is
derived from the stretched MJCF mesh and the printed STL (ICP, mean error below the sampling noise) and pinned to the hole centres of the
printed parts (shoulder / elbow horn axis).
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
ARMS = REPO / "src/robot/arms"
KIT = REPO / "hardware/so101_extended_print"
STL_LONG = KIT / "stl/long_arm"
STL_STOCK = KIT / "stl/stock_oriented"
sys.path.insert(0, str(ARMS)); sys.path.insert(0, str(HERE.parent))
sys.path.append(str(Path.home() / ".local/opt/fea"))
CCX = str(Path.home() / ".local/opt/ccx/bin/ccx")
import os as _os
SPRING_MEASURED = _os.environ.get("STRUCT_SPRING", "") == "measured"      # 1: the user's hang-tested spring (src/robot/arms/spring_measured.json) instead of the old 0.302 N/mm / 70 mm spec spring
SPRING_TAG = "_spm" if SPRING_MEASURED else ""                             # suffix of the dumps and result files, so old and measured runs never overwrite each other
SCRATCH = Path.home() / ".cache/claude-scratch/hw/structural"          # big meshes / .frd files (never committed; on disk, /tmp is RAM)
SCRATCH.mkdir(parents=True, exist_ok=True)
RESULTS = REPO / "results/structural"

G = 9.81
STALL_NM = 30 * 0.0980665                     # STS3215 12 V stall, 2.94 N.m
STALL_NMM = STALL_NM * 1000

# body-frame mesh placement of the stock link meshes in the MJCF (pos, m); mesh frame -> body frame is a 180 deg rotation about x
_GEOM_POS = {"upper": (-0.065085, 0.012, 0.0182), "fore": (-0.0648499, -0.032, 0.0182)}
# mesh frame (mm, as stretched) -> print frame:  p = R m + t     (R from the 48-symmetry search, t from the horn-axis hole centres)
_R = {"upper": np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], float), "fore": np.array([[-1, 0, 0], [0, 0, -1], [0, -1, 0]], float)}
_T = {"upper": np.array([77.035, 35.44, -0.25]), "fore": np.array([76.85, 30.24, -20.2])}
BODY = {"upper": "upper_arm", "fore": "lower_arm"}


def to_print(link: str):
    """Affine map body frame (m) -> print frame (mm): returns (A, c) with p = A @ b + c."""
    px, py, pz = _GEOM_POS[link]
    flip = np.diag([1.0, -1.0, -1.0])
    # m_mm = flip @ (b - pos) * 1000
    A = _R[link] @ flip * 1000.0
    c = _T[link] - A @ np.array([px, py, pz])
    return A, c


# interface axes in the print frame (mm): horn / servo axis runs along y; (x, z) of the axis
AXIS_XZ = {"upper": {"prox": (11.95, 11.75)}, "fore": {"prox": (12.0, 11.8)}}

# Materials. Moduli/strengths are typical datasheet / literature values for FDM PLA(+) and PETG at 0.2 mm layers, NOT measured here.
# Orthotropic in the print frame: in-plane (x, y) vs build direction z.  E_z / E_xy ~ 0.8-0.9 and a much lower tensile strength across layers.
MAT = {
    "PLA": dict(E_xy=3200.0, E_z=2700.0, nu=0.35, G_xz=1000.0, sy_xy=45.0, sy_z_nom=30.0, tau_z_nom=18.0, rho=1.24e-9, name="PLA / PLA+"),
    # --- Bambu Lab technical data sheets (issue #32 materials study; dry, 100% infill specimens, ISO 527): E (X-Y / Z), tensile strength (X-Y / Z).
    # G_xz = 0.37 E_z and tau_z = 0.6 sy_z follow the PLA row above. The 50% inter-layer knock-down (LAYER_KD) is applied on top, as for PLA.
    "PLA_TDS": dict(E_xy=2680.0, E_z=2160.0, nu=0.35, G_xz=800.0, sy_xy=39.0, sy_z_nom=35.0, tau_z_nom=21.0, rho=1.24e-9, name="PLA Basic (Bambu TDS V2.0)"),
    "PETG_TDS": dict(E_xy=1460.0, E_z=1120.0, nu=0.38, G_xz=415.0, sy_xy=48.0, sy_z_nom=39.0, tau_z_nom=23.4, rho=1.25e-9, name="PETG Basic (Bambu TDS V2.0)"),
    "ABS_TDS": dict(E_xy=2200.0, E_z=1960.0, nu=0.35, G_xz=725.0, sy_xy=41.0, sy_z_nom=32.0, tau_z_nom=19.2, rho=1.05e-9, name="ABS (Bambu TDS V2.0)"),
    "ASA_TDS": dict(E_xy=2450.0, E_z=2120.0, nu=0.35, G_xz=785.0, sy_xy=52.0, sy_z_nom=35.0, tau_z_nom=21.0, rho=1.05e-9, name="ASA (Bambu TDS V2.0)"),
    "PETGCF_TDS": dict(E_xy=2460.0, E_z=1340.0, nu=0.36, G_xz=500.0, sy_xy=59.0, sy_z_nom=38.0, tau_z_nom=22.8, rho=1.25e-9, name="PETG-CF (Bambu TDS V2.0)"),
    "PAHTCF_TDS": dict(E_xy=3860.0, E_z=2180.0, nu=0.35, G_xz=800.0, sy_xy=88.0, sy_z_nom=64.0, tau_z_nom=38.4, rho=1.06e-9, name="PAHT-CF (Bambu TDS V2.0, dry, annealed)"),
    "PA6CF_TDS": dict(E_xy=4430.0, E_z=2170.0, nu=0.35, G_xz=800.0, sy_xy=102.0, sy_z_nom=48.0, tau_z_nom=28.8, rho=1.09e-9, name="PA6-CF (Bambu TDS V3.0, dry, annealed)"),
    "PETG": dict(E_xy=2000.0, E_z=1800.0, nu=0.38, G_xz=650.0, sy_xy=45.0, sy_z_nom=28.0, tau_z_nom=17.0, rho=1.27e-9, name="PETG"),
}
# Inter-layer strength knock-down (task: 40-60 %): the strength across layers = (1 - KD) x nominal
LAYER_KD = {"base": 0.5, "low": 0.4, "high": 0.6}
# 20% gyroid infill: effective modulus ~ 0.20-0.25 of solid (gyroid is near-isotropic, E ~ rho^1.3..1.5); we use 0.20 (stress in the core is not critical)
INFILL_E_FRAC = float(__import__('os').environ.get('STRUCT_INFILL_E', '0.20'))      # env STRUCT_INFILL_E: infill stiffness fraction (= infill density, Voigt upper bound) for the per-region strength study
# Print kit slicer settings (slicer/*/process_flattened.json): 4 walls x 0.42 mm, 5 top / 3 bottom layers at 0.2 mm, 20% gyroid
WALL_T = int(__import__('os').environ.get('STRUCT_WALLS', '4')) * 0.42          # env STRUCT_WALLS: perimeter count for the per-region strength study
TOP_T = 1.0
BOT_T = 0.6


STL_NAME = {"upper": "Upper_arm_SO101_plus125.stl", "fore": "Under_arm_SO101_plus125.stl"}
GAP_CUT_X = {"upper": 130.0, "fore": 130.0}      # print-frame x inside the constant-section gap of the +125 plates (62..187 mm): vertices beyond it move


def _kit_file(rel: str) -> Path:
    """File of the print kit, read from this working tree only (hardware/so101_extended_print/<rel>). A missing file raises FileNotFoundError: it never shells out to git
    (the old fallback read files from print-kit branches that are deleted or archived)."""
    p = KIT / rel
    if not p.exists():
        raise FileNotFoundError(f"print-kit file {rel} is not in {KIT}")
    return p


def _stretched(link: str, ext: float) -> Path:
    base = STL_LONG / STL_NAME[link]
    if not base.exists():                      # the +125 plates moved to stl/candidates/long125 (byte-identical to the old stl/long_arm file)
        base = KIT / "stl/candidates/long125" / STL_NAME[link]
    if abs(ext - 125.0) < 1e-9:
        return base
    out = SCRATCH / "stl" / f"{link}_ext{ext:g}.stl"
    if not out.exists():
        import trimesh
        out.parent.mkdir(exist_ok=True, parents=True)
        m = trimesh.load(base); v = m.vertices.copy(); v[v[:, 0] > GAP_CUT_X[link], 0] += ext - 125.0; m.vertices = v; m.export(out)
    return out


def stl_path(link: str, ext: float, spring: bool = False) -> Path:
    """Geometry in the print frame. +125: the final STL of the print kit. +150: the print kit's own STLs (forearm: stl/long_arm/Under_arm_SO101_plus150.stl;
    upper arm with spring ear: Upper_arm_SO101_plus150_spring.stl, re-posed into the print frame by a 48-symmetry + ICP fit to the stretched plate).
    Other extensions: the +125 plate stretched in its constant-section gap (vertices beyond GAP_CUT_X move by ext-125 mm, as lengthen_stl.py does)."""
    if link == "fore" and spring == "yup":                      # split forearm assembled (print-kit-fixes); elbow-end piece printed standing on its cheek face
        return _kit_file("stl/split/assembled/Under_arm_SO101_plus150_assembled_split.stl")
    if link == "fore" and abs(ext - 150.0) < 1e-9:
        return _kit_file("stl/long_arm/Under_arm_SO101_plus150.stl")
    if link == "upper" and spring == "yup":                  # split link, shoulder-end piece B printed standing (print-kit-fixes): whole assembled link, same native frame as the gusseted ear plate
        out = SCRATCH / "stl" / "upper_ext140_split_assembled_print.stl"
        if not out.exists():
            import trimesh
            from scipy.spatial import cKDTree
            ref = trimesh.load(_stretched("upper", 140.0)); gus = trimesh.load(_kit_file("stl/long_arm/Upper_arm_SO101_plus140_spring.stl"))
            R = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)
            sr, ss = ref.sample(30000), gus.sample(30000); tr = cKDTree(sr); x = ss @ R.T; x = x - x.min(0) + sr.min(0)
            for _ in range(30):
                d, i = tr.query(x); x = x + np.median(sr[i] - x, axis=0)
            t = np.median(x - ss @ R.T, axis=0)
            src = trimesh.load(_kit_file("stl/split/assembled/Upper_arm_SO101_plus140_spring_assembled_split.stl"))
            trimesh.Trimesh(src.vertices @ R.T + t, src.faces.copy(), process=False).export(out)
        return out
    if link == "upper" and spring:
        gusset = (spring is not False and spring != "v1" and abs(ext - 140.0) < 1e-9)       # print-kit-split: ear with root gusset, 6 perimeters
        out = SCRATCH / "stl" / f"upper_ext{ext:g}_spring{'_gusset' if gusset else ''}_print.stl"
        if not out.exists():
            import trimesh
            from scipy.spatial import cKDTree
            # the print kit's spring-ear plate (printed ear-up) is the plate rotated 180 deg about the diagonal x=-y axis of our plate frame (ear ends up at
            # z<0, 3 mm from the MuJoCo spring anchor; servo-lining area doubles vs the unflipped fit). Rotation fixed, translation by ICP to the +150 plate.
            ref_ext = 140.0 if gusset else 150.0
            ref = trimesh.load(_stretched("upper", ref_ext))
            src = trimesh.load(_kit_file("stl/long_arm/Upper_arm_SO101_plus140_spring.stl" if gusset else "stl/long_arm/Upper_arm_SO101_plus150_spring.stl"))
            R = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)
            sr, ss = ref.sample(30000), src.sample(30000); tr = cKDTree(sr)
            x = ss @ R.T; x = x - x.min(0) + sr.min(0)
            for _ in range(30):
                d, i = tr.query(x); x = x + np.median(sr[i] - x, axis=0)
            t = np.median(x - ss @ R.T, axis=0)
            v = src.vertices @ R.T + t
            v[v[:, 0] > GAP_CUT_X["upper"], 0] += ext - ref_ext
            trimesh.Trimesh(v, src.faces.copy(), process=False).export(out)
        return out
    return _stretched(link, ext)


def servo_pose(link: str, ext):
    """(pos, quat wxyz) of the carried servo in the link's body frame (m); x shifts with the extension."""
    sx = {"upper": -0.11257, "fore": -0.1224}[link] - ext_of(link, ext) / 1000.0
    pos = {"upper": (sx, -0.0155, 0.0187), "fore": (sx, 0.0052, 0.0187)}[link]
    quat = {"upper": (4.56308e-16, -0.707107, 0.707107, -1.37383e-16), "fore": (7.21645e-16, 1.56949e-15, 1, -3.33067e-16)}[link]
    return pos, quat


def ext_of(link: str, ext) -> float:
    """Extension (mm) of one link; `ext` is a float (both links) or (dU, dF)."""
    if isinstance(ext, (tuple, list)):
        return float(ext[0] if link == "upper" else ext[1])
    return float(ext)


def ext_tag(ext) -> str:
    return f"{ext_of('upper', ext):g}_{ext_of('fore', ext):g}"


def parse_ext(s: str):
    """'125' -> 125.0 (both links); '140,150' -> (140.0, 150.0)."""
    p = [float(x) for x in str(s).split(",")]
    return p[0] if len(p) == 1 else (p[0], p[1])
