# wrist_flex and gripper both ended up with ID 6. With the gripper unplugged,
# the only motor at ID 6 is wrist_flex; move it to its proper ID (4).
import time

import scservo_sdk as scs
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00"
robot = SO101Follower(SO101FollowerConfig(port=PORT, id="Follower"))
bus = robot.bus


def clean_pings(motor_id, tries=20):
    ok = 0
    for _ in range(tries):
        _, res, _ = bus.packet_handler.ping(bus.port_handler, motor_id)
        ok += res == scs.COMM_SUCCESS
        time.sleep(0.02)
    return ok


input("Unplug the cable between wrist_roll and the gripper, then press enter.")
bus._connect(handshake=False)
bus.set_baudrate(1_000_000)

at4, at6 = clean_pings(4), clean_pings(6)
print(f"ID 4: {at4}/20 clean, ID 6: {at6}/20 clean")
if at4 > 15 and at6 == 0:
    raise SystemExit("wrist_flex is already at ID 4. Nothing to do.")
if at6 < 18:
    raise SystemExit(
        "ID 6 still isn't answering cleanly, so it's not safe to change it. Is the gripper unplugged?"
    )

for attempt in range(1, 11):
    try:
        bus.setup_motor("wrist_flex", initial_baudrate=1_000_000, initial_id=6)
        break
    except Exception as e:
        print(f"  attempt {attempt} failed: {e}")
        time.sleep(0.2)

at4, at6 = clean_pings(4), clean_pings(6)
print(f"After: ID 4: {at4}/20 clean, ID 6: {at6}/20 clean")
if at4 > 15 and at6 == 0:
    print("wrist_flex is now ID 4. Plug the gripper back in.")
else:
    raise SystemExit("Couldn't confirm the change.")
