"""board_model.json (src/robot/board_geometry.py, #35/#37, robot-base frame, mm) -> the planner's `Layout` (metres),
plus the touch-verification refinement of the board model.

The a1 CAVEAT: the loader cannot know which side the robot plays; the corner labels in board_model.json say where
a1 is. The robot colour is therefore an explicit argument. The sim planner's convention is that the robot plays
BLACK from the near side: rank 8 nearest the arm, files a..h run towards -X (yaw 0). For a White robot the squares
are flipped by 180 degrees (a1 <-> h8) so that rank 1 is nearest the arm. If the labels in the model contradict
the declared colour (the far edge is nearer to the arm than the near edge) we raise instead of guessing."""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from . import paths  # noqa: F401
from ik_chess.geometry import DEFAULT, Layout, layout_for  # noqa: E402


def load_model(path_or_dict):
    from board_geometry import load_board_model  # src/robot (merged in #37)
    return load_board_model(path_or_dict)


def _dist_xy(p):
    return float(np.hypot(p[0], p[1]))


def check_orientation(bm, robot_color: str) -> None:
    """Raise if the a1 labelling contradicts `robot_color` ('black' | 'white')."""
    if robot_color not in ("black", "white"):
        raise ValueError("robot_color must be 'black' or 'white'")
    c = bm.corners_mm
    near_rank1 = 0.5 * (_dist_xy(c["a1"]) + _dist_xy(c["h1"]))
    near_rank8 = 0.5 * (_dist_xy(c["a8"]) + _dist_xy(c["h8"]))
    f, r = np.array(bm.files_dir[:2]), np.array(bm.ranks_dir[:2])
    if f[0] * r[1] - f[1] * r[0] <= 0:
        raise ValueError("board_model is mirrored (files x ranks is not counter-clockwise): corners mislabelled")
    if robot_color == "black" and not near_rank8 < near_rank1:
        raise ValueError("robot_color=black needs rank 8 nearest the arm, but the model has rank 1 nearer. Either the "
                         "robot plays White (pass robot_color='white') or a1 was labelled on the wrong corner.")
    if robot_color == "white" and not near_rank1 < near_rank8:
        raise ValueError("robot_color=white needs rank 1 nearest the arm, but the model has rank 8 nearer. Either the "
                         "robot plays Black or a1 was labelled on the wrong corner.")
    if abs(bm.normal[2]) < 0.99:
        raise ValueError(f"board is tilted (normal z = {bm.normal[2]:.3f}); the planner assumes a flat board")


def resolve_profiles(path) -> str:
    """THE piece-profile file for the planner, the runner and every check: the repo's own `calib/<name>` (resolved relative to the repo), never an absolute path written on another PC (calib/ik_real.json carried
    /home/jack/Desktop/...). A path that exists outside the repo's calib/ is used only when the repo has no file of that name."""
    from pathlib import Path
    repo = Path(__file__).resolve().parents[2] / "calib" / Path(str(path)).name
    if repo.exists():
        return str(repo)
    if Path(str(path)).exists():
        return str(path)
    raise FileNotFoundError(f"piece profiles {path}: not in this repo's calib/ and not at that path")


def layout_from_board_model(bm, robot_color: str = "black", setup: dict | None = None, arm: str = "extended") -> Layout:
    """`setup` overrides (world = robot-base frame, metres): tray_gap, tray_pitch, tray_cols, tray_rows, tray_sides
    ([-1] = graveyard on robot 0's -X side only), human_keeps_captures (the person keeps the robot's pieces they
    capture: the robot's tray holds only its own captures), clock_center [x, y],
    clock_yaw_deg, clock_size [long, short, height], button_dx, button_travel, button_protrude, piece_scale, piece_set,
    hinge_gap (folding board: extra gap between ranks 4 and 5, metres; board_model.square_mm must then be the true square),
    arm_raise (the arm's base height above the table, metres; every calibration file must be in the frame it defines),
    piece_profiles (path of measure_pieces.py output: plan with the measured set at scale 1 instead of a board-scaled one).
    The board pose comes from the model; the default tray/clock placement is the planner's `layout_for`."""
    check_orientation(bm, robot_color)
    setup = dict(setup or {})
    setup.pop("_warnings", None)
    prof = setup.pop("piece_profiles", None)
    if prof:                       # camera-measured pieces: true size, independent of the board
        from ik_chess.geometry import register_piece_profiles
        setup["piece_set"] = register_piece_profiles(resolve_profiles(prof))
        setup.setdefault("piece_scale", 1.0)
    sq = bm.square_mm / 1000.0
    # Planner convention (yaw 0): files run towards -X. The model's files direction fixes the yaw for either colour.
    phi = np.degrees(np.arctan2(bm.files_dir[1], bm.files_dir[0]))
    yaw = float((phi - 180.0 + 180.0) % 360.0 - 180.0)
    base = layout_for(sq, arm, robot_white=(robot_color == "white"), **({"piece_set": setup["piece_set"]} if "piece_set" in setup else {}))     # the fit check runs on the set actually used (never rescaled: #146)
    kw = dict(center=(bm.center_mm[0] / 1000.0, bm.center_mm[1] / 1000.0), yaw_deg=yaw,
              board_thick=bm.top_surface_z_mm / 1000.0,
              border=(bm.border_mm / 1000.0 if bm.border_mm else base.border),
              piece_scale=float(setup.pop("piece_scale", base.piece_scale)))
    for k in ("tray_gap", "tray_pitch", "tray_cols", "tray_rows", "button_dx", "button_travel", "button_protrude",
              "clock_yaw_deg", "piece_set", "hinge_gap", "arm_raise", "human_keeps_captures", "table_top", "table_level", "jaw_shift"):
        if k in setup:
            kw[k] = setup[k]
    for k in ("clock_center", "clock_size", "tray_sides"):
        if k in setup:
            kw[k] = tuple(setup[k])
    if setup.get("wrist_geoms"):           # computed by the twin from the hand-eye (real/wrist_housing.py); hashable tuples
        kw["wrist_geoms"] = tuple(tuple(tuple(x) if isinstance(x, (list, tuple)) else x for x in g) for g in setup["wrist_geoms"])
    if setup.get("wrist_mass"):             # (kg, (x, y, z) m in the gripper frame), computed by the twin (real/wrist_housing.housing_mass)
        kw["wrist_mass"] = (float(setup["wrist_mass"][0]), tuple(float(v) for v in setup["wrist_mass"][1]))
    if "clock_center" not in kw:      # the default clock position is relative to the board: follow the measured centre
        dc = np.array(kw["center"]) - np.array(base.center)
        kw["clock_center"] = tuple(np.array(base.clock_center) + dc)
    lay = base.with_(**kw)
    sd = setup.get("surface")
    if sd:                       # measured board surface (BoardSurface coefficients; the frame comes from this layout): docs/BOARD_SURFACE.md
        from ik_chess.surface import BoardSurface
        d0 = BoardSurface.from_layout(lay, order=int(sd.get("order", 3))).to_dict()
        d0.update({k: sd[k] for k in ("coef", "cov", "plane_sigma", "tilt_sigma_deg", "method") if k in sd})
        lay = lay.with_(surface=BoardSurface.from_dict(d0))
    mode = setup.get("board_tilt", "model")
    extra = float(setup.get("tilt_extra_deg", 0.0))
    if mode != "flat" and (abs(bm.normal[2] - 1.0) > 1e-6 or extra):
        lay = _tilt_layout(lay, bm, extra)
    return lay


def tilt_rotation(normal, extra_deg=0.0):
    """R (sim <- real) taking the board normal (real robot frame; optionally rotated by `extra_deg` about the real x axis: the uncertainty of the tilt) onto +z."""
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    if extra_deg:
        a = np.deg2rad(extra_deg)
        Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
        n = Rx @ n
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z)
    c = float(n @ z)
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1.0 + c)


def _tilt_layout(lay, bm, extra_deg=0.0):
    """The planner assumes a flat board. A tilted board (normal != z) is handled by working in the frame in which it IS flat: the scene is the real frame rotated by R about the board centre, and the ARM is mounted
    tilted by R at the rotated base position (gravity rotates with it). Joint angles are frame-agnostic, so plans carry over; `to_real` / `from_real` map TCP positions to and from the robot frame."""
    R = tilt_rotation(bm.normal, extra_deg)
    C = np.array([lay.center[0], lay.center[1], lay.board_thick])
    rx, ry, ryaw = lay.robots[0]
    B = C + R @ (np.array([rx, ry, lay.arm_raise]) - C)
    return lay.with_(robots=((float(B[0]), float(B[1]), ryaw),) + tuple(lay.robots[1:]), arm_raise=float(B[2]),
                     scene_tilt=tuple(float(v) for v in R.flatten()), tilt_center=tuple(float(v) for v in C))


# ------------------------------------------------------------------------------------------------ touch refinement
def refine_board_model(bm, touches: dict, hover_mm: float = 0.0):
    """Refine the board model from touches. `touches` maps a point name -> measured TCP xyz in the robot frame (mm):
    a corner ('a1','h1','h8','a8') or a square centre ('e4'). The arm was `hover_mm` above the surface (1-2 mm).
    Fits a rigid motion (dx, dy, yaw about the board centre, dz) of the whole model to the touches (2-D Kabsch; >= 2
    points needed, 3+ give a residual check). The square size is kept; the scale implied by the touches is reported.
    Returns (new_model, report) where report has residuals_mm, shift_mm, yaw_deg, dz_mm, scale_ratio."""
    names = list(touches)
    if len(names) < 2:
        raise ValueError("need at least 2 touches (3 recommended: a1, h8 and h1 or a8)")
    P = np.array([bm.corners_mm[n][:2] if n in bm.corners_mm else bm.square_center(n)[:2] for n in names], float)
    M = np.array([np.asarray(touches[n], float)[:2] for n in names])
    zm = np.array([np.asarray(touches[n], float)[2] for n in names]) - hover_mm
    zp = np.array([bm.top_surface_z_mm for _ in names], float)
    cp, cm = P.mean(0), M.mean(0)
    H = (P - cp).T @ (M - cm)
    dth = float(np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1]))
    R = np.array([[np.cos(dth), -np.sin(dth)], [np.sin(dth), np.cos(dth)]])
    t = cm - R @ cp
    dz = float(np.mean(zm - zp))
    pred = P @ R.T + t
    resid = np.linalg.norm(pred - M, axis=1)
    scale = float(np.sum(np.linalg.norm(M - cm, axis=1)) / max(np.sum(np.linalg.norm(P - cp, axis=1)), 1e-9))

    def xf(p):
        p = np.asarray(p, float)
        return np.array([*(R @ p[:2] + t), p[2] + dz])

    def rot(v):
        v = np.asarray(v, float)
        return np.array([*(R @ v[:2]), v[2]])

    new = replace(
        bm,
        corners_mm={k: xf(v).tolist() for k, v in bm.corners_mm.items()},
        center_mm=xf(bm.center_mm).tolist(),
        top_surface_z_mm=float(bm.top_surface_z_mm + dz),
        files_dir=rot(bm.files_dir).tolist(), ranks_dir=rot(bm.ranks_dir).tolist(),
        yaw_deg=float(bm.yaw_deg + np.degrees(dth)),
        notes={**bm.notes, "touch_refine": {"points": names, "yaw_deg": float(np.degrees(dth)), "dz_mm": dz,
                                            "shift_mm": (t + (R @ cp - cp) * 0).tolist()}})
    report = dict(residuals_mm=dict(zip(names, resid.round(2).tolist())), yaw_deg=float(np.degrees(dth)), dz_mm=dz,
                  shift_mm=(pred - P).mean(0).round(2).tolist(), scale_ratio=scale,
                  ok=bool(resid.max() < 2.0 and abs(scale - 1) < 0.01))
    return new, report


def default_board_model():
    """The team's nominal board (24.75 cm, 30.9 mm squares) 238 mm in front of the base, robot = Black. ONLY for dry
    runs and tests: real modes refuse it, because nothing about it was measured."""
    from board_geometry import load_board_model
    s, c = 30.9, np.array([0.0, 238.0, 23.5])
    f, r = np.array([-1.0, 0, 0]), np.array([0, -1.0, 0])
    r = np.array([-f[1], f[0], 0.0])        # CCW 90 of files = (0, -1, 0)
    a1 = c - 4 * s * f - 4 * s * r
    corners = {"a1": a1, "h1": a1 + 8 * s * f, "h8": a1 + 8 * s * (f + r), "a8": a1 + 8 * s * r}
    return load_board_model(dict(corners_mm={k: v.tolist() for k, v in corners.items()}, corner_sigma_mm={}, square_mm=s,
                                 top_surface_z_mm=23.5, normal=[0, 0, 1], yaw_deg=180.0, center_mm=c.tolist(),
                                 files_dir=f.tolist(), ranks_dir=r.tolist(), views_used=[], reproj_rms_px={},
                                 method="NOMINAL-NOT-MEASURED"))
