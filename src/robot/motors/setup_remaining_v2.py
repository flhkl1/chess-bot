# Same as lerobot-setup-motors, but only for the joints that weren't done yet.
# Skips lerobot's single-broadcast search (flaky on this line) since new motors
# are always at ID 1 / 1,000,000 baud, and retries missed replies.
import time

import scservo_sdk as scs
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00"
robot = SO101Follower(SO101FollowerConfig(port=PORT, id="Follower"))
bus = robot.bus


def ping(motor_id, tries=20):
    for _ in range(tries):
        _, res, _ = bus.packet_handler.ping(bus.port_handler, motor_id)
        if res == scs.COMM_SUCCESS:
            return True
        time.sleep(0.02)
    return False


for motor in ("shoulder_lift", "shoulder_pan"):
    target = bus.motors[motor].id
    input(f"Connect the controller board to the '{motor}' motor only and press enter.")
    bus._connect(handshake=False) if not bus.is_connected else None
    bus.set_baudrate(1_000_000)
    if ping(target, tries=5) and not ping(1, tries=5):
        print(f"'{motor}' already has id {target}, skipping")
        continue
    if not ping(1):
        raise SystemExit(f"No motor answering at ID 1. Check the '{motor}' cable and power.")
    for attempt in range(1, 11):
        try:
            bus.setup_motor(motor, initial_baudrate=1_000_000, initial_id=1)
            break
        except Exception as e:
            print(f"  attempt {attempt} failed: {e}")
            time.sleep(0.2)
    if ping(target):
        print(f"'{motor}' motor id set to {target}")
    else:
        raise SystemExit(f"Could not confirm '{motor}' at id {target}.")
