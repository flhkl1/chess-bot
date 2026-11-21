"""READ-ONLY scan of every follower servo's protection / torque settings and live status, side by side.
Nothing is written: no torque change, no goal, no EEPROM. The port is closed with disable_torque=False.

  python ik_chess/real/servo_scan.py [--config calib/ik_real.json]

Compare the elbow column with the others: LeRobot writes gripper-only protective limits (Max_Torque_Limit 500,
Protection_Current 250, Overload_Torque 25) to whatever motor has ID 6; a motor that was ever ID 6 keeps them."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.config import Config  # noqa: E402
from lerobot.motors import Motor, MotorNormMode  # noqa: E402
from lerobot.motors.feetech import FeetechMotorsBus  # noqa: E402

REGS = ["Model_Number", "Firmware_Major_Version", "Firmware_Minor_Version",
        "Max_Torque_Limit", "Torque_Limit", "Protection_Current", "Protective_Torque", "Protection_Time",
        "Overload_Torque", "Over_Current_Protection_Time", "Unloading_Condition", "LED_Alarm_Condition",
        "Max_Temperature_Limit", "Max_Voltage_Limit", "Min_Voltage_Limit", "P_Coefficient", "D_Coefficient",
        "I_Coefficient", "Minimum_Startup_Force", "Min_Position_Limit", "Max_Position_Limit", "Homing_Offset",
        "Torque_Enable", "Status", "Present_Voltage", "Present_Temperature", "Present_Load", "Present_Current",
        "Present_Position"]
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--out", default="calib/servo_scan.json")
    a = ap.parse_args()
    cfg = Config.load(a.config)
    motors = {n: Motor(i + 1, "sts3215", MotorNormMode.DEGREES) for i, n in enumerate(NAMES)}
    bus = FeetechMotorsBus(cfg.port, motors)          # no calibration: raw register values only
    bus.connect(handshake=True)
    res = {n: {} for n in NAMES}
    try:
        for reg in REGS:
            for n in NAMES:
                try:
                    res[n][reg] = int(bus.read(reg, n, normalize=False, num_retry=3))
                except Exception as e:      # noqa: BLE001
                    res[n][reg] = f"ERR {type(e).__name__}"
    finally:
        bus.disconnect(disable_torque=False)         # never touch torque
    w = 14
    print(f"{'register':30s}" + "".join(f"{n[:w - 1]:>{w}s}" for n in NAMES))
    for reg in REGS:
        vals = [res[n][reg] for n in NAMES]
        odd = len({v for i, v in enumerate(vals) if i != 5}) > 1 and reg not in (
            "Present_Position", "Homing_Offset", "Min_Position_Limit", "Max_Position_Limit", "Present_Load",
            "Present_Current", "Present_Temperature", "Present_Voltage")
        print(f"{reg:30s}" + "".join(f"{str(v):>{w}s}" for v in vals) + ("   <- differs among arm joints" if odd else ""))
    Path(a.out).write_text(json.dumps(res, indent=1))
    print("saved", a.out)


if __name__ == "__main__":
    main()
