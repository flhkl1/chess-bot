"""Thin import of the shared wrist-camera module (src/robot/wrist_cam.py, PR #30) from the repo root."""
import sys
from pathlib import Path

_R = Path(__file__).resolve().parents[2] / "src" / "robot"
_FALLBACK = Path("/home/andrew/berkeley/cs180/final_project/chess-bot-wristcam/src/robot")
sys.path.insert(0, str(_R if (_R / "wrist_cam.py").exists() else _FALLBACK))
import wrist_cam as W  # noqa: E402
import wrist_hw  # noqa: E402,F401


def _hw():
    return wrist_hw


def mount() -> str:
    """Wrist-camera pose name, read at build time: IK_WRIST_MOUNT (e.g. kripner_fit, hexnut_official) if set, else hexnut_official when IK_WRIST_HW=1,
    else "handeye" = Jack's real camera, the calibrated pose in calib/wrist_hand_eye.json."""
    import os
    if os.environ.get("IK_WRIST_MOUNT") or _hw().enabled():
        return _hw().mount_name()
    return "handeye"


def mount_pose(name: str | None = None):
    """T_gripper<-camera (4x4, OpenCV axes) for a mount name; "handeye" is the measured calibration."""
    name = name or mount()
    if name == "handeye":
        from . import wristrig
        return wristrig.hand_eye()
    return W.mount_pose(name)


def __getattr__(name):          # `wristcam.MOUNT` stays readable (now evaluated on access, not at import)
    if name == "MOUNT":
        return mount()
    raise AttributeError(name)
