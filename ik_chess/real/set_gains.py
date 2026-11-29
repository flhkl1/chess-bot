"""Set the position-loop gains (P_Coefficient, D_Coefficient) of NAMED follower servos, safely. NOT YET RUN ON HARDWARE: run --dry-run first, with the arm supported (#141, docs/REAL_CHECK_GAINS.md).

  python ik_chess/real/set_gains.py --joints shoulder_lift,elbow_flex --p 32 --d 64 --dry-run   # prints current and planned values, writes NOTHING
  python ik_chess/real/set_gains.py --joints shoulder_lift,elbow_flex --p 32 --d 64             # arm LIMP and SUPPORTED; typed confirmation
  python ik_chess/real/set_gains.py --joints shoulder_lift,elbow_flex --restore                 # P 16 / D 32, LeRobot's defaults

Why a tool: LeRobot writes P / D only on a LIMP connect (SO101FollowerConfig.position_p_coefficient / position_d_coefficient, default 16 / 32) and ik_chess/real/driver.py never passes other values; a limp connect
also writes 16 / 32 back. So the gains are set here, then the arm is HELD (torque on) so the next connect finds torque on, skips configure() and keeps them (they live in the servo's EEPROM).
Sequence (set_gains): read Torque_Enable of ALL six servos and REFUSE if any is on; read the current P / D of the named joints; with --dry-run stop there; ask for the typed confirmation; write P and D to the
named joints ONLY; read both back and fail loudly on any mismatch (torque stays OFF then); only then goal = present on every servo and torque ON on every servo (the arm holds where it was placed).
The port is closed with disable_torque=False: it never drops the arm."""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
DEFAULT_P, DEFAULT_D = 16, 32            # LeRobot's position_p_coefficient / position_d_coefficient
CONFIRM = "HOLD"


class GainError(RuntimeError):
    pass


def resolve_values(restore: bool, p, d):
    """-> (P, D). --restore means 16 / 32 and excludes --p / --d; otherwise both are required and must be integers in 1..254."""
    if restore:
        if p is not None or d is not None:
            raise ValueError("--restore takes no --p / --d")
        return DEFAULT_P, DEFAULT_D
    if p is None or d is None:
        raise ValueError("give --p and --d, or --restore")
    for name, v in (("P", p), ("D", d)):
        if int(v) != v or not 1 <= int(v) <= 254:
            raise ValueError(f"{name} must be an integer in 1..254, got {v}")
    return int(p), int(d)


def set_gains(bus, joints, p: int, d: int, dry_run: bool = False, confirm=None, out=print) -> dict:
    """bus: anything with read(reg, name, normalize=False, num_retry=3), write(reg, name, value, normalize=False) and enable_torque(names, num_retry=3).
    -> {joint: (P, D) before}. Raises GainError (torque on, read-back mismatch, declined confirmation) before any torque is switched on."""
    joints = list(joints)
    bad = [j for j in joints if j not in NAMES]
    if bad or not joints:
        raise ValueError(f"unknown or empty joint list {joints}; choose from {NAMES}")
    on = [n for n in NAMES if int(bus.read("Torque_Enable", n, normalize=False, num_retry=3))]
    if on:
        raise GainError(f"torque is ON on {on}: refusing. Support the arm, power-cycle the servos (or release the torque), and retry with the arm limp.")
    before = {j: (int(bus.read("P_Coefficient", j, normalize=False, num_retry=3)), int(bus.read("D_Coefficient", j, normalize=False, num_retry=3))) for j in joints}
    for j in joints:
        out(f"{j:14s} now P {before[j][0]:3d} D {before[j][1]:3d}  ->  P {p:3d} D {d:3d}")
    if dry_run:
        out("dry run: nothing written, torque untouched")
        return before
    if confirm is not None and not confirm():
        raise GainError("not confirmed: nothing written")
    for j in joints:
        bus.write("P_Coefficient", j, p, normalize=False)
        bus.write("D_Coefficient", j, d, normalize=False)
    for j in joints:
        got = (int(bus.read("P_Coefficient", j, normalize=False, num_retry=3)), int(bus.read("D_Coefficient", j, normalize=False, num_retry=3)))
        if got != (p, d):
            raise GainError(f"read-back mismatch on {j}: wrote P {p} D {d}, read P {got[0]} D {got[1]} (a write was lost; torque stays OFF; power-cycle and retry)")
    for n in NAMES:                                          # goal = present BEFORE any torque comes on: no jump
        bus.write("Goal_Position", n, int(bus.read("Present_Position", n, normalize=False, num_retry=3)), normalize=False)
    bus.enable_torque(NAMES, num_retry=3)
    out(f"read back OK: P {p} D {d} on {joints}; every servo now holds its present position (torque ON)")
    return before


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--joints", default="shoulder_lift,elbow_flex")
    ap.add_argument("--p", type=int, default=None)
    ap.add_argument("--d", type=int, default=None)
    ap.add_argument("--restore", action="store_true", help="P 16 / D 32 (LeRobot defaults)")
    ap.add_argument("--dry-run", action="store_true", help="print current and planned values, write nothing")
    ap.add_argument("--config", default=None)
    a = ap.parse_args(argv)
    try:
        p, d = resolve_values(a.restore, a.p, a.d)
    except ValueError as e:
        ap.error(str(e))
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from real.config import Config
    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus
    cfg = Config.load(a.config)
    bus = FeetechMotorsBus(cfg.port, {n: Motor(i + 1, "sts3215", MotorNormMode.DEGREES) for i, n in enumerate(NAMES)})
    bus.connect(handshake=True)
    try:
        set_gains(bus, [j.strip() for j in a.joints.split(",") if j.strip()], p, d, dry_run=a.dry_run,
                  confirm=lambda: input(f"Arm LIMP and SUPPORTED? Type {CONFIRM} to write the gains and hold the arm: ").strip() == CONFIRM)
    except (GainError, ValueError) as e:
        print(f"FAILED: {e}")
        return 1
    finally:
        bus.disconnect(disable_torque=False)             # never touch torque
    return 0


if __name__ == "__main__":
    sys.exit(main())
