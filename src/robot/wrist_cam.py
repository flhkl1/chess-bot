"""Shared wrist-camera model for the SO-101: intrinsics, FK-based pose, board-frame helpers.

Self-contained (numpy only; cv2 for crops). Used by the IK chess player (ik_chess/, eye-in-hand
refinement) and by the wrist probe (issue #21); keep the API stable.

Frames
  robot : Kripner's world: arm base at the origin (raised ARM_RAISE), +Y toward the board, +Z up, metres.
  board : origin = board centre on the playing surface, x/y along the board axes (yaw about +Z), z up, MILLIMETRES.
  camera: OpenCV convention (x right, y down, z forward), metres inside `camera_pose`, mm when it is a board->camera transform.

Joint state = 5 arm joints in MODEL radians (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll;
zero at the range midpoint, the SO-101 URDF's zero). Convert calibrated degrees with Kripner's
arm.mapping (J._CAL.deg_to_rad) first; the gripper does not move the camera (it is on the fixed jaw link).

Calibration status: the lens model (fx, fy, cx, cy, dist) is a real ChArUco calibration (calib/camera_intrinsics_wrist.json,
Kripner's, 0.58 px RMS). `rectified_K` is the pinhole the sim renders and that his Undistorter produces
(hfov 74.9 deg, centred principal point). The mount pose (WRIST_T/LOOK_AT/UP in gripper_link) is Kripner's
fitted rig; there is NO hand-eye calibration of our own arm yet, so on the real arm the pose has the
error of that rig plus joint-offset error (issue #8). Pass `mount=` (a name in MOUNTS, a 4x4, or a triple) to override once calibrated.
"""
from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
URDF = HERE / "assets" / "so101.urdf"
INTRINSICS = HERE.parents[1] / "calib" / "camera_intrinsics_wrist.json"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
ARM_RAISE = 0.0055                       # m, the cam-stand baseplate under the arm
CAM_HFOV = 74.9                          # deg, rectified pinhole (sim camera = Undistorter output)

# Mounts, each (lens position, a point on the optical axis, image-up) in the gripper_link frame, metres.
#  "kripner_fit": Kripner's rig fitted on the real arm (his wrist frames; hex-nut-style mount). DEFAULT.
#  "hexnut_official": derived from TheRobotStudio/SO-ARM100 Simulation/SO101/so101_new_calib_camera.xml
#      (Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module): wrist_camera body pose = mount (-0.0150, 0.0240,
#      -0.0315, quat .4998 -.5002 .4998 -.5002) o camera (-0.04941, -0.03813, 0.0175, quat .3798 -.5965 -.3798 -.5965);
#      the module's optical axis is its +z (lens side, front face at z = 26.3 mm from the module origin), image x
#      right = module +x. Its axis matches Kripner's fit to 0.6 deg, its lens centre is within 6 mm: the CAD cannot
#      locate the optical centre inside the module, so keep the fitted one for the real arm.
_HEX_O = np.array([0.0025, 0.0734, 0.0066])
_HEX_Z = np.array([0.0, -0.424, -0.906])
MOUNTS = {
    "kripner_fit": ((0.0042, 0.0662, -0.0124), (0.0045, 0.0229, -0.1025), (0.9998, -0.0166, 0.0113)),
    "hexnut_official": (tuple(_HEX_O + 0.0263 * _HEX_Z), tuple(_HEX_O + 0.0263 * _HEX_Z + _HEX_Z), (1.0, 0.0, 0.0)),
}
WRIST_T, WRIST_LOOK_AT, WRIST_UP = MOUNTS["kripner_fit"]


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _T(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def _load_chain():
    root = ET.parse(URDF).getroot()
    J = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = np.array([float(v) for v in o.get("xyz").split()]) if o is not None else np.zeros(3)
        rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()] if o is not None else [0, 0, 0]
        J[j.get("name")] = _T(_rz(rpy[2]) @ _ry(rpy[1]) @ _rx(rpy[0]), xyz)   # URDF fixed-axis rpy
    return [J[n] for n in ARM_JOINTS]


_CHAIN = _load_chain()
BASE = _T(_rz(np.pi / 2), (0.0, 0.0, ARM_RAISE))     # robot frame -> base_link (arm faces +Y)


def gripper_pose(q) -> np.ndarray:
    """4x4 T_robot<-gripper_link for 5 model joint radians."""
    T = BASE
    for Tf, qi in zip(_CHAIN, q):
        T = T @ Tf @ _T(_rz(qi), np.zeros(3))
    return T


def _look_at_cv(t, look_at, up) -> np.ndarray:
    """Rotation columns (right, down, forward) in the parent frame for an eye/look_at/up rig."""
    t, look_at, up = (np.asarray(v, float) for v in (t, look_at, up))
    f = look_at - t
    f /= np.linalg.norm(f)
    x = np.cross(f, up)
    x /= np.linalg.norm(x)
    y = np.cross(f, x)
    return np.stack([x, y, f], 1)


def mount_pose(mount="kripner_fit") -> np.ndarray:
    """4x4 T_gripper_link<-camera (OpenCV axes) for a named mount in MOUNTS, or a (t, look_at, up) triple."""
    t, look_at, up = MOUNTS[mount] if isinstance(mount, str) else mount
    return _T(_look_at_cv(t, look_at, up), t)


def camera_pose(joint_state, mount: np.ndarray | None = None) -> np.ndarray:
    """4x4 T_robot<-camera (OpenCV axes, metres) for 5 arm joints in model radians."""
    return gripper_pose(np.asarray(joint_state, float)[:5]) @ (mount_pose() if mount is None else (mount if isinstance(mount, np.ndarray) else mount_pose(mount)))


def rectified_K(w: int = 640, h: int = 360, hfov_deg: float = CAM_HFOV) -> np.ndarray:
    """The pinhole the sim renders and Kripner's Undistorter produces (square pixels, centred pp)."""
    f = (w / 2.0) / np.tan(np.radians(hfov_deg / 2.0))
    return np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1.0]])


def raw_intrinsics() -> tuple[np.ndarray, np.ndarray, tuple[int, int]]:
    """(K, dist, (w, h)) of the real lens at its calibration size (1280x720)."""
    c = json.loads(INTRINSICS.read_text())
    K = np.array([[c["fx"], 0, c["cx"]], [0, c["fy"], c["cy"]], [0, 0, 1.0]])
    return K, np.asarray(c["dist_coeffs"], float), tuple(c["image_size"])


# ---- board frame --------------------------------------------------------------------------------
def robot_from_board(center_xy, yaw_deg: float = 0.0, top_z: float = 0.0235) -> np.ndarray:
    """4x4 T_robot<-board: board-frame points in MILLIMETRES -> robot-frame points in metres."""
    c, s = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg))
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:3, 3] = [center_xy[0], center_xy[1], top_z]
    T[:3, :3] *= 1e-3                      # mm -> m on the rotation block
    return T


def board_to_camera(joint_state, center_xy, yaw_deg=0.0, top_z=0.0235, mount=None) -> np.ndarray:
    """4x4 T_cam<-board: board-frame points in mm -> camera-frame points in metres. Pass to `project`."""
    return np.linalg.inv(camera_pose(joint_state, mount)) @ robot_from_board(center_xy, yaw_deg, top_z)


def camera_to_board(joint_state, center_xy, yaw_deg=0.0, top_z=0.0235, mount=None) -> np.ndarray:
    """Inverse of board_to_camera (camera-m points -> board-mm points)."""
    return np.linalg.inv(board_to_camera(joint_state, center_xy, yaw_deg, top_z, mount))


def project(points_board_mm, T_cam_board: np.ndarray, K: np.ndarray | None = None, size=(640, 360)):
    """Board-frame points (N,3) in mm -> (pixels (N,2), depth_m (N,)). T_cam_board from `board_to_camera`.
    Points behind the camera get depth <= 0 (pixel values then meaningless)."""
    K = rectified_K(*size) if K is None else K
    p = np.atleast_2d(np.asarray(points_board_mm, float))
    ph = np.concatenate([p, np.ones((len(p), 1))], 1)
    pc = (T_cam_board @ ph.T).T[:, :3]
    z = pc[:, 2]
    uv = (K @ pc.T).T
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = uv[:, :2] / uv[:, 2:3]
    return uv, z


def unproject_to_plane(pixels, T_cam_board: np.ndarray, K: np.ndarray | None = None, size=(640, 360), z_mm=0.0):
    """Pixels (N,2) -> board-frame points (N,3) in mm on the plane z = z_mm (e.g. the board surface or a piece top)."""
    K = rectified_K(*size) if K is None else K
    uv = np.atleast_2d(np.asarray(pixels, float))
    rays = (np.linalg.inv(K) @ np.concatenate([uv, np.ones((len(uv), 1))], 1).T).T       # camera, unit z
    Tb = np.linalg.inv(T_cam_board)                                                       # board mm <- camera m
    o = Tb[:3, 3]
    d = (Tb[:3, :3] @ rays.T).T
    s = (z_mm - o[2]) / d[:, 2]
    return o + d * s[:, None]


def crop_square(image: np.ndarray, square_xy_mm, T_cam_board: np.ndarray, K: np.ndarray | None = None,
                half_mm: float = 20.0, z_mm: float = 0.0, out: int = 96) -> np.ndarray:
    """Crop (resized to out x out) of the image around a board point: the axis-aligned (in the image) box
    that contains the square of half-size `half_mm` centred at `square_xy_mm` at height z_mm."""
    import cv2
    h, w = image.shape[:2]
    K = rectified_K(w, h) if K is None else K
    cx, cy = square_xy_mm
    corners = [(cx + a * half_mm, cy + b * half_mm, z_mm) for a in (-1, 1) for b in (-1, 1)]
    uv, z = project(corners, T_cam_board, K, (w, h))
    if np.any(z <= 0):
        raise ValueError("square is behind the camera")
    x0, y0 = np.floor(uv.min(0)).astype(int)
    x1, y1 = np.ceil(uv.max(0)).astype(int)
    pad = max(0, -x0, -y0, x1 - w, y1 - h)
    img = np.pad(image, ((pad, pad), (pad, pad), (0, 0)), mode="constant") if pad else image
    c = img[y0 + pad:y1 + pad, x0 + pad:x1 + pad]
    if c.size == 0:
        raise ValueError("crop is empty")
    return cv2.resize(c, (out, out), interpolation=cv2.INTER_AREA)
