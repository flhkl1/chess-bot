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
    """Wrist-camera pose name, read at build time: IK_WRIST_MOUNT, else hexnut_official when IK_WRIST_HW=1, else kripner_fit (src/robot/wrist_hw.py)."""
    return _hw().mount_name()


def __getattr__(name):          # `wristcam.MOUNT` stays readable (now evaluated on access, not at import)
    if name == "MOUNT":
        return mount()
    raise AttributeError(name)
