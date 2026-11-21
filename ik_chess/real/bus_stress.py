"""READ-ONLY bus stress test: for --seconds, read every servo as fast as the bus allows (a group read of all positions
like the runner's, then per-servo reads of position, load, voltage, temperature, status) and count, per servo, failed
reads (no reply / bad checksum) and implausible values (temperature jumps > 5 C, voltage off by > 1 V, position jumps
> 50 ticks between consecutive reads). Writes nothing; the port is closed with disable_torque=False.

  python ik_chess/real/bus_stress.py [--seconds 30]
"""
import argparse
import sys
import time
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.config import Config  # noqa: E402
from lerobot.motors import Motor, MotorNormMode  # noqa: E402
from lerobot.motors.feetech import FeetechMotorsBus  # noqa: E402

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--config", default=None)
    a = ap.parse_args()
    cfg = Config.load(a.config)
    bus = FeetechMotorsBus(cfg.port, {n: Motor(i + 1, "sts3215", MotorNormMode.DEGREES) for i, n in enumerate(NAMES)})
    bus.connect(handshake=False)
    fail, odd, n = defaultdict(int), defaultdict(int), defaultdict(int)
    sync_fail, sync_n = 0, 0
    last = {}
    t0 = time.time()
    try:
        while time.time() - t0 < a.seconds:
            sync_n += 1
            try:
                bus.sync_read("Present_Position", normalize=False)
            except Exception:      # noqa: BLE001
                sync_fail += 1
            for m in NAMES:
                for reg, jump in (("Present_Position", 50), ("Present_Temperature", 5), ("Present_Voltage", 10),
                                  ("Present_Load", None), ("Status", None)):
                    n[(m, reg)] += 1
                    try:
                        v = int(bus.read(reg, m, normalize=False))
                    except Exception:      # noqa: BLE001
                        fail[(m, reg)] += 1
                        continue
                    if reg == "Status" and v:
                        odd[(m, reg)] += 1
                    if jump and (m, reg) in last and abs(v - last[(m, reg)]) > jump:
                        odd[(m, reg)] += 1
                    last[(m, reg)] = v
    finally:
        bus.disconnect(disable_torque=False)
    dur = time.time() - t0
    print(f"{dur:.0f} s, {sync_n} rounds ({sync_n / dur:.0f} Hz); group position reads failed {sync_fail}/{sync_n}")
    regs = ["Present_Position", "Present_Temperature", "Present_Voltage", "Present_Load", "Status"]
    print(f"{'servo':14s}" + "".join(f"{r.replace('Present_', ''):>22s}" for r in regs) + "   (failed / implausible of N)")
    for m in NAMES:
        print(f"{m:14s}" + "".join(f"{fail[(m, r)]:>8d} / {odd[(m, r)]:<4d} of {n[(m, r)]:<5d}" for r in regs))


if __name__ == "__main__":
    main()
