# Same as lerobot-setup-motors, but only for the joints that weren't done yet.
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00"
robot = SO101Follower(SO101FollowerConfig(port=PORT, id="Follower"))
for motor in ("shoulder_lift", "shoulder_pan"):
    input(f"Connect the controller board to the '{motor}' motor only and press enter.")
    robot.bus.setup_motor(motor)
    print(f"'{motor}' motor id set to {robot.bus.motors[motor].id}")
