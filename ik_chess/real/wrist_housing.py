"""The wrist camera's housing and bracket as collision solids on the twin's gripper (gripper frame, metres).

What it physically is (phone clips "hover test over the board" / "low hover test, top-down", the CS180 demo playlist, 2026-11-23): a bare global-shutter camera board (PCB, four
corner screws, black lens barrel) on a thin flat white square plate, about 38 x 43 mm seen from above, carried on a short flat white tab that leaves the gripper servo sideways
beside the fixed jaw; the lens looks down the fingers. "Housing" below = the box around plate + lens barrel + tab, and "bracket" = the tab. The box is a CONSERVATIVE envelope:
from the overhead frame the measured outline is x -13..32, y -30..22 mm in camera axes (plate + tab), and the box is that +3 mm (52 x 58 mm), so it fully contains the measured camera
(do not trim it below that outline). Depth along the lens axis is z -17..+6 mm: the lens front (+6) back to the plate back, about 20 mm of plate + lens barrel (edge-on photo: plate 3-4 mm,
lens barrel ~12 mm; estimate +-5 mm) + 3 mm pad; it was -26 until 2026-11-24 (no planned move changed: Ruy + game 1 re-plans, max 0.01 mm). The lens faces the board, so pieces and the board meet the front face. It is a sim/planner envelope, not a CAD model; tightening it changes the real twin's clearance margin.

Jack's wrist camera is NOT the official hex-nut mount (src/robot/wrist_hw.py on nov21): the hand-eye calibration
(calib/wrist_hand_eye.json, 15:01) puts the camera centre at (3, 49, -68) mm in the gripper frame, 52 mm from the
official lens position and 14 deg off its axis. It sits in a white housing on an L-bracket off the side of the jaw,
about 30 mm above the finger tips (the TCP is at z = -98 mm). Measured on game 1 (runs/20261121_184503):
  * overhead frame t=43.5 (the g7 grasp): the housing's 4 corners back-projected onto its back plane (20 mm behind
    the camera centre): 50 x 44 mm, in camera axes x -13..32, y -30..22 mm (the lens is off-centre in it);
  * side video t=289-292: carrying the rook h8 -> f8 with the wrist roll at +2.08 rad, the bracket and housing ran
    into the shoulder housing (elbow 0.73 rad measured vs 0.93 commanded; abort "tracking error 17.1 deg").
The twin had no geometry for it, so neither the planner's clearance nor its physics could see it.

setup.wrist_housing (calib/ik_real.json):
  box_cam_mm  [x0, x1, y0, y1, z0, z1]: the housing as a box in the camera's own axes (OpenCV: x right, y down, z out
              of the lens), relative to the hand-eye camera centre: the measured outline + 3 mm, back to the lens front;
  bracket_mm  [[p0, p1, r], ...]: capsules in the gripper frame (mm) from the jaw housing to the camera housing.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


def _quat(R):
    """Rotation matrix -> MuJoCo quaternion (w, x, y, z)."""
    import mujoco
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).flatten())
    return q


def housing_geoms(hand_eye, spec) -> tuple:
    """(("box", pos, quat, half), ("capsule", fromto, r), ...) in the gripper frame, metres; () without a hand-eye."""
    p = Path(hand_eye)
    if not spec or not p.exists():
        return ()
    T = np.asarray(json.loads(p.read_text())["T_gripper_cam"], float)
    R, c = T[:3, :3], T[:3, 3]
    x0, x1, y0, y1, z0, z1 = np.asarray(spec["box_cam_mm"], float) / 1000.0
    centre = c + R @ np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    out = [("box", tuple(round(float(v), 6) for v in centre), tuple(round(float(v), 6) for v in _quat(R)),
            (round((x1 - x0) / 2, 6), round((y1 - y0) / 2, 6), round((z1 - z0) / 2, 6)))]
    for p0, p1, r in spec.get("bracket_mm", ()):
        out.append(("capsule", tuple(round(float(v) / 1000.0, 6) for v in (*p0, *p1)), round(float(r) / 1000.0, 6)))
    return tuple(out)


def contact_geoms(hand_eye, spec) -> tuple:
    """The REAL camera as physics solids (gripper frame, metres): the thin plate and the lens barrel, for contacts in the truth world. () without a hand-eye or without the keys.
    plate = the envelope's lateral outline (plate + tab, measured on the overhead frame) at the plate's real thickness `plate_z_mm`; lens = a cylinder `lens_mm` {r, z} on the optical axis
    through the hand-eye camera centre. Both lie inside the planner's envelope box (`box_cam_mm`), which stays planner-only (no contacts). Plate thickness and lens size are from the
    phone clips (a thin plate of 3-4 mm, a ~12 mm barrel of ~13 mm diameter): estimates, +-2 mm."""
    p = Path(hand_eye)
    if not spec or not p.exists() or "plate_z_mm" not in spec or "lens_mm" not in spec:
        return ()
    T = np.asarray(json.loads(p.read_text())["T_gripper_cam"], float)
    R, c = T[:3, :3], T[:3, 3]
    x0, x1, y0, y1, _z0, _z1 = np.asarray(spec["box_cam_mm"], float) / 1000.0
    pz0, pz1 = np.asarray(spec["plate_z_mm"], float) / 1000.0
    pc = c + R @ np.array([(x0 + x1) / 2, (y0 + y1) / 2, (pz0 + pz1) / 2])
    q = tuple(round(float(v), 6) for v in _quat(R))
    out = [("box", tuple(round(float(v), 6) for v in pc), q, (round((x1 - x0) / 2, 6), round((y1 - y0) / 2, 6), round((pz1 - pz0) / 2, 6)))]
    lz0, lz1 = np.asarray(spec["lens_mm"]["z"], float) / 1000.0
    lc = c + R @ np.array([0.0, 0.0, (lz0 + lz1) / 2])
    out.append(("cylinder", tuple(round(float(v), 6) for v in lc), q, (round(float(spec["lens_mm"]["r"]) / 1000.0, 6), round((lz1 - lz0) / 2, 6))))
    return tuple(out)


# The camera + plate/tab + screws + cable stub mass is hardware/so101_extended_print/masses_pla.json "wrist_camera" (ESTIMATE, not weighed: 35 g, of which the kit's printed mount is 12.3 g), the ONE source of
# truth, also read by src/robot/arms/pla_masses.wrist_camera_mass_kg. Placed at the hand-eye camera centre, 49 mm off the roll axis. Override with `mass_g` in setup.wrist_housing for one rig.
_MASSES_JSON = Path(__file__).resolve().parents[2] / "hardware" / "so101_extended_print" / "masses_pla.json"


def _camera_mass_g() -> float:
    c = json.loads(_MASSES_JSON.read_text())["wrist_camera"]
    return float(c["measured_g"] if c.get("measured_g") is not None else c["total_g"])


WRIST_HOUSING_MASS_G = _camera_mass_g()


def housing_mass(hand_eye, spec):
    """(mass kg, (x, y, z) m in the gripper frame) of the wrist camera + bracket + housing as a point mass at the hand-eye camera centre, or () without a hand-eye."""
    p = Path(hand_eye)
    if not spec or not p.exists():
        return ()
    c = np.asarray(json.loads(p.read_text())["T_gripper_cam"], float)[:3, 3]
    return (float(spec.get("mass_g", _camera_mass_g())) / 1000.0, tuple(round(float(v), 6) for v in c))
