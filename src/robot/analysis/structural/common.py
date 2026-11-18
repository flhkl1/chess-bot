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
SCRATCH = Path("/tmp/claude-1000/structural")          # big meshes / .frd files (never committed)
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
    "PETG": dict(E_xy=2000.0, E_z=1800.0, nu=0.38, G_xz=650.0, sy_xy=45.0, sy_z_nom=28.0, tau_z_nom=17.0, rho=1.27e-9, name="PETG"),
}
# Inter-layer strength knock-down (task: 40-60 %): the strength across layers = (1 - KD) x nominal
LAYER_KD = {"base": 0.5, "low": 0.4, "high": 0.6}
# 20% gyroid infill: effective modulus ~ 0.20-0.25 of solid (gyroid is near-isotropic, E ~ rho^1.3..1.5); we use 0.20 (stress in the core is not critical)
INFILL_E_FRAC = 0.20
# Print kit slicer settings (slicer/*/process_flattened.json): 4 walls x 0.42 mm, 5 top / 3 bottom layers at 0.2 mm, 20% gyroid
WALL_T = 4 * 0.42
TOP_T = 1.0
BOT_T = 0.6
