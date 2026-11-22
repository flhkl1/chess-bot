"""Swap the IDs of two motors on one bus, through a free temporary ID so they never collide.

Used 2026-11-09 to swap the follower's elbow_flex and wrist_flex (IDs 3 and 4), which had been
assigned to each other's joints. Each step checks the destination ID is free first and that the
motor answers at its new ID afterwards. Recalibrate the arm afterwards: offsets are per motor.

  python src/robot/motors/swap_ids.py /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00 3 4
"""

import argparse
import time

import scservo_sdk as scs
from lerobot.motors.feetech import FeetechMotorsBus

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("a", type=int)
ap.add_argument("b", type=int)
ap.add_argument("--tmp", type=int, default=10)
args = ap.parse_args()

bus = FeetechMotorsBus(port=args.port, motors={})
bus.connect(handshake=False)
bus.set_baudrate(1_000_000)
pk, ph = bus.packet_handler, bus.port_handler


def alive(i):
    return sum(pk.ping(ph, i)[1] == scs.COMM_SUCCESS for _ in range(10))


def move(src, dst):
    assert alive(dst) == 0, f"id {dst} already taken"
    bus._disable_torque(src, "sts3215", num_retry=5)  # also unlocks EEPROM (Lock = 0)
    bus._write(5, 1, src, dst, num_retry=5)  # ID register: address 5, 1 byte
    time.sleep(0.1)
    assert alive(dst) >= 8 and alive(src) == 0, f"move {src}->{dst} not confirmed"
    print(f"moved {src} -> {dst}")


assert alive(args.tmp) == 0, f"temporary id {args.tmp} is in use"
move(args.a, args.tmp)
move(args.b, args.a)
move(args.tmp, args.b)
print({i: f"{alive(i)}/10" for i in range(1, 11) if alive(i)})
bus.disconnect(disable_torque=False)
