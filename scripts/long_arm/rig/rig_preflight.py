#!/usr/bin/env python3
# Runs on the rig laptop (needs /dev/ttyACM0 and pyserial in the rig venv). Called by play_white.sh; it writes servo RAM, never moves the arm.
"""Servo preflight for the long arm, run by play_white.sh before every game (no Claude needed).

Reads every servo (IDs 1-6 on /dev/ttyACM0, Feetech STS3215) and fixes what a previous program can leave behind:
  * Acceleration (RAM 41) must be 254 and Goal_Speed (RAM 46-47) must be 0. On 2026-12-15 a test driver left 10 / 300 in the
    servos' RAM and every later game crawled and stalled ("why is the arm being dumb"). Wrong values are rewritten here.
  * Status (RAM 65) must be 0: any set bit is a servo protection (voltage, overheat, overload, ...). Not fixable here: FAIL.
  * Temperature (RAM 63) must be below MAX_C (the game cools the arm between tries above 60 C).
  * Torque (RAM 40): reported only; the game's own connect turns it on without a jump.
Moves nothing. Exit 0 = PASS (after any fixes), 1 = FAIL (the reason is printed)."""
import sys
import time

import serial

PORT, BAUD, IDS = "/dev/ttyACM0", 1_000_000, [1, 2, 3, 4, 5, 6]
NAMES = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist_pitch", 5: "wrist_roll", 6: "gripper"}
MAX_C = 60


class Bus:
    def __init__(self):
        self.s = serial.Serial(PORT, BAUD, timeout=0.02)

    def _tx(self, sid, ins, params):
        body = [sid, len(params) + 2, ins] + list(params)
        self.s.reset_input_buffer()
        self.s.write(bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF]))

    def _rx(self, n):
        buf, t0 = b"", time.time()
        while time.time() - t0 < 0.1:
            buf += self.s.read(64)
            i = buf.find(b"\xff\xff")
            if i >= 0 and len(buf) >= i + 4 and len(buf) >= i + 4 + buf[i + 3]:
                return list(buf[i + 5:i + 5 + n])
        raise IOError("no reply")

    def read(self, sid, addr, n):
        for _ in range(3):
            try:
                self._tx(sid, 0x02, [addr, n])
                d = self._rx(n)
                if len(d) == n:
                    return d
            except IOError:
                pass
        raise IOError(f"servo {sid} ({NAMES[sid]}): no reply")

    def write(self, sid, addr, data):
        self._tx(sid, 0x03, [addr] + list(data))
        try:
            self._rx(0)
        except IOError:
            pass


def main():
    try:
        bus = Bus()
    except Exception as ex:  # noqa: BLE001
        print(f"PREFLIGHT FAIL: cannot open {PORT}: {ex} (is another program holding the arm?)")
        return 1
    fails, fixed = [], []
    for sid in IDS:
        try:
            acc = bus.read(sid, 41, 1)[0]
            lo, hi = bus.read(sid, 46, 2)
            spd = lo | (hi << 8)
            if acc != 254 or spd != 0:
                bus.write(sid, 41, [254])
                bus.write(sid, 46, [0, 0])
                acc2 = bus.read(sid, 41, 1)[0]
                lo, hi = bus.read(sid, 46, 2)
                spd2 = lo | (hi << 8)
                fixed.append(f"{NAMES[sid]}: accel {acc}->{acc2}, goal speed {spd}->{spd2}")
                if acc2 != 254 or spd2 != 0:
                    fails.append(f"{NAMES[sid]}: accel/goal speed did not stick ({acc2}/{spd2})")
            temp = bus.read(sid, 63, 1)[0]
            status = bus.read(sid, 65, 1)[0]
            torque = bus.read(sid, 40, 1)[0]
            volt = bus.read(sid, 62, 1)[0] / 10.0
            print(f"  {sid} {NAMES[sid]:<12} {temp:>3} C  {volt:4.1f} V  torque {'on' if torque else 'OFF'}  status {status}")
            if status:
                fails.append(f"{NAMES[sid]}: protection status {status:#04x} (power-cycle the arm)")
            if temp >= MAX_C:
                fails.append(f"{NAMES[sid]}: {temp} C (limit {MAX_C} C): let it cool")
        except IOError as ex:
            fails.append(str(ex))
    for f in fixed:
        print(f"  FIXED {f}")
    if fails:
        print("PREFLIGHT FAIL: " + "; ".join(fails))
        return 1
    print("PREFLIGHT PASS" + (f" (fixed {len(fixed)} servo(s))" if fixed else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
