"""sys.path setup shared by every module: sim package, src/robot (joint_bridge, wrist_cam) and Kripner's repo
(arm.mapping). Kripner's repo ships a package called `chess` that would shadow python-chess, so it is APPENDED."""
import os
import sys
from pathlib import Path

PROJ = Path(__file__).resolve().parents[1]            # .../ik_chess
ROOT = PROJ.parent                                    # repo root
SRC_ROBOT = ROOT / "src" / "robot"
MAIN_CHECKOUT = Path("/home/andrew/berkeley/cs180/final_project/chess-bot")


def vla_dir() -> Path | None:
    for p in (os.environ.get("VLA_CHESS"), ROOT / "third_party" / "vla-chess", MAIN_CHECKOUT / "third_party" / "vla-chess"):
        if p and (Path(p) / "arm" / "mapping.py").exists():
            return Path(p)
    return None


def setup() -> None:
    for p in (PROJ, SRC_ROBOT):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    v = vla_dir()
    if v is not None and str(v) not in sys.path:
        sys.path.append(str(v))


setup()
