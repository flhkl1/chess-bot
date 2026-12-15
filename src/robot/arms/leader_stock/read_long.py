#!/usr/bin/env python3
"""READ-ONLY joint readout of the LONG follower (or the stock leader): no torque change, no goal, no EEPROM write.

Opens the bus without calibration (handshake = pings and firmware reads only), reads Torque_Enable, Homing_Offset, Min/Max_Position_Limit and
Present_Position of the six servos, and closes the port with disable_torque=False (the torque stays as it was). Then:
  - compares the servo registers with the calibration JSON: a mismatch means the calibration was not written to this arm, or the file is another arm's;
  - prints every joint in LeRobot degrees (what teleop_long/record_long use) and in degrees from the middle pose (raw 2048: the frame of the
    -55 / +75 deg lift limits; the long arm's spring post is at about -60 deg in it).

  python src/robot/arms/leader_stock/read_long.py --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00
  python src/robot/arms/leader_stock/read_long.py --port <leader port> --leader            # the leader (id `leader`)
  python src/robot/arms/leader_stock/read_long.py --port <follower port> --watch shoulder_lift   # live readout, e.g. the spring slack point (#400 D)

Safe to run with the arm limp or holding: it never writes. Still, run it only with the person at the robot (AGENTS.md).
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import teleop_long as T  # noqa: E402

REGS = ("Torque_Enable", "Homing_Offset", "Min_Position_Limit", "Max_Position_Limit")
TICKS = 4096


def mid_deg(raw):
    """Degrees from the middle pose (homing puts it at raw 2048)."""
    return (float(raw) - 2048.0) * 360.0 / TICKS


def lerobot_deg(raw, c):
    """LeRobot's DEGREES normalisation for the arm joints, its 0-100 RANGE_0_100 for the gripper."""
    if c is None:
        return float("nan")
    lo, hi = c["range_min"], c["range_max"]
    return 100.0 * (raw - lo) / (hi - lo) if c.get("_gripper") else (raw - 0.5 * (lo + hi)) * 360.0 / T.MAX_RES


def rows(cal: dict, regs: dict, present: dict):
    """Per motor: registers vs the calibration file, and the present position. Pure (no hardware)."""
    out = []
    for m in T.MOTORS:
        c = dict(cal[m], _gripper=(m == "gripper")) if m in cal else None
        want = None if c is None else {"Homing_Offset": c["homing_offset"], "Min_Position_Limit": c["range_min"], "Max_Position_Limit": c["range_max"]}
        bad = [] if want is None else [r for r, v in want.items() if int(regs[r][m]) != int(v)]
        raw = int(present[m])
        out.append(dict(joint=m, torque=int(regs["Torque_Enable"][m]), homing=int(regs["Homing_Offset"][m]), min=int(regs["Min_Position_Limit"][m]),
                        max=int(regs["Max_Position_Limit"][m]), raw=raw, lerobot_deg=lerobot_deg(raw, c), mid_deg=mid_deg(raw),
                        range_mid_deg=(mid_deg(regs["Min_Position_Limit"][m]), mid_deg(regs["Max_Position_Limit"][m])), mismatch=bad))
    return out


def print_rows(rs, echo=print):
    echo(f"{'joint':14s}{'torque':>7s}{'homing':>8s}{'min':>6s}{'max':>6s}{'raw':>6s}{'LeRobot':>9s}{'from mid':>10s}   range from mid (deg)   vs file")
    for r in rs:
        lo, hi = r["range_mid_deg"]
        echo(f"{r['joint']:14s}{r['torque']:>7d}{r['homing']:>8d}{r['min']:>6d}{r['max']:>6d}{r['raw']:>6d}{r['lerobot_deg']:>9.2f}{r['mid_deg']:>10.2f}"
             f"   {lo:+7.1f} .. {hi:+6.1f}    " + ("MISMATCH " + ",".join(r["mismatch"]) if r["mismatch"] else "ok"))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--leader", action="store_true", help="read the leader: calibration teleoperators/so_leader/<id>.json, default id 'leader'")
    ap.add_argument("--id", help=f"calibration id (default {T.DEFAULT_FOLLOWER_ID}, or {T.DEFAULT_LEADER_ID} with --leader)")
    ap.add_argument("--calib", help="calibration JSON (default: $HF_LEROBOT_CALIBRATION/... for the id)")
    ap.add_argument("--watch", metavar="JOINT", help="after the table, print this joint's position live until Ctrl-C")
    ap.add_argument("--hz", type=float, default=5.0)
    a = ap.parse_args(argv)
    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus
    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, ROBOTS, TELEOPERATORS
    ident = a.id or (T.DEFAULT_LEADER_ID if a.leader else T.DEFAULT_FOLLOWER_ID)
    cp = Path(a.calib) if a.calib else (HF_LEROBOT_CALIBRATION / TELEOPERATORS / "so_leader" if a.leader else HF_LEROBOT_CALIBRATION / ROBOTS / "so_follower") / f"{ident}.json"
    cal = T.load_cal(cp) if cp.is_file() else {}
    print(f"calibration: {cp}" + ("" if cal else "  (NOT FOUND: registers and positions only)"))
    if a.watch and a.watch not in T.MOTORS:
        ap.error(f"--watch must be one of {T.MOTORS}")
    bus = FeetechMotorsBus(a.port, {m: Motor(i + 1, "sts3215", MotorNormMode.DEGREES) for i, m in enumerate(T.MOTORS)})   # no calibration: raw values only
    bus.connect(handshake=True)
    try:
        regs = {r: bus.sync_read(r, normalize=False, num_retry=3) for r in REGS}
        print_rows(rows(cal, regs, bus.sync_read("Present_Position", normalize=False, num_retry=3)))
        if a.watch:
            c = dict(cal[a.watch], _gripper=(a.watch == "gripper")) if a.watch in cal else None
            print(f"watching {a.watch} (Ctrl-C stops): raw, LeRobot deg, deg from the middle pose")
            while True:
                raw = int(bus.sync_read("Present_Position", [a.watch], normalize=False, num_retry=3)[a.watch])
                print(f"\r{a.watch} raw {raw:5d}   LeRobot {lerobot_deg(raw, c):+8.2f}   from mid {mid_deg(raw):+8.2f} deg   ", end="", flush=True)
                time.sleep(1.0 / a.hz)
    except KeyboardInterrupt:
        print()
    finally:
        bus.disconnect(disable_torque=False)         # never touch torque


if __name__ == "__main__":
    main()
