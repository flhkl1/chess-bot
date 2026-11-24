"""Run lerobot's own motor check (the one lelab runs before calibrating) several times in a row.

The check pings IDs 1-6 once each and fails on any missed reply, so it is stricter than bus_health.py.
On 2026-11-09 it failed 5/5 while a scan seconds earlier found all six motors: the leader's power
supply was cutting in and out. Passing N/N in a row means the arm is ready to calibrate.

  python src/robot/motors/lerobot_handshake.py /dev/ttyACM0 --n 3
"""

import argparse

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--n", type=int, default=3)
a = ap.parse_args()

for n in range(a.n):
    motors = {m: Motor(i + 1, "sts3215", MotorNormMode.RANGE_M100_100) for i, m in enumerate(NAMES)}
    bus = FeetechMotorsBus(port=a.port, motors=motors)
    try:
        bus.connect(handshake=True)
        print(f"check {n + 1}: OK")
    except Exception as e:
        print(f"check {n + 1}: FAILED, {str(e).splitlines()[-1]}")
    finally:
        bus.port_handler.closePort()
