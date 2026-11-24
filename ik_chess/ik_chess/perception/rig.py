"""The calibrated rig, one source of truth per camera (robot frame, millimetres, z up).

Fixed cameras: `cfg.extrinsics_overhead` (calib/extrinsics_overhead.json: overhead + diagonal K, dist, T_rc) as board_geometry.Camera.
Board: calib/board_model.json (BoardModel: corners, square_mm, normal, files_dir/ranks_dir). Square index is r*8+f (a1 = 0).
Wrist (see wrist_pose): twin FK -> from_scene -> hand-eye mount (calib/wrist_hand_eye.json) with the UNDISTORTED newK of
calib/camera_intrinsics_wrist.json, as real/wrist_look.py does. NOT src/robot/wrist_cam.camera_pose (other FK chain, other mount, 75 deg lens)."""
from __future__ import annotations

import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

_IK = Path(__file__).resolve().parents[2]
if str(_IK) not in sys.path:
    sys.path.insert(0, str(_IK))
import real  # noqa: E402,F401  (sets up sys.path for src/robot)
from real.config import Config  # noqa: E402

SQ = [f + r for r in "12345678" for f in "abcdefgh"]      # index r*8+f
TYPES = ("pawn", "knight", "bishop", "rook", "queen", "king")


@dataclass
class FixedCam:
    name: str
    cam: object          # board_geometry.Camera
    size: tuple


@dataclass
class Rig:
    cfg: Config
    bm: object
    cams: dict           # name -> FixedCam
    centres: np.ndarray  # (64,3) mm, square centres on the board surface
    sq_mm: float
    heights: dict        # type -> height mm (measured)
    radii: dict          # type -> base radius mm (measured, lowest slice)
    wrist_K: np.ndarray
    wrist_size: tuple
    mount: np.ndarray    # T_gripper<-camera (m)

    @staticmethod
    def load(cfg_path=None) -> "Rig":
        from board_geometry import Camera
        from real import handeye as H
        from real.boardlayout import load_model
        from real.cameras import Undistort
        cfg = Config.load(cfg_path)
        bm = load_model(cfg.board_model)
        cams = {c["name"]: FixedCam(c["name"], Camera.from_dict(c), tuple(cfg.cam_size)) for c in json.load(open(cfg.extrinsics_overhead))}
        centres = np.array([bm.square_center(n) for n in SQ], float)
        prof = json.loads((Path(cfg.board_model).parent / "piece_profiles.json").read_text())["measured"]
        und = Undistort(Path(cfg.intrinsics_dir) / "camera_intrinsics_wrist.json")
        return Rig(cfg, bm, cams, centres, float(bm.square_mm),
                   {t: 1000.0 * prof[t]["h"] for t in TYPES}, {t: float(max(prof[t]["r"][:3])) for t in TYPES},
                   und.newK, tuple(und.size), H.load_mount(cfg.hand_eye))

    def square_corners(self, i, inner=1.0):
        """(4,3) mm corners of square i on the board plane."""
        f, r = np.array(self.bm.files_dir), np.array(self.bm.ranks_dir)
        h = 0.5 * inner * self.sq_mm
        return np.array([self.centres[i] + sx * h * f + sy * h * r for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
