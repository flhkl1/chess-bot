"""Read the joints (the arm leaned fully back on the shoulder mount, spring removed) and the servos' supply voltage; leave the arm limp."""
import sys, time, numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.driver import LeRobotDriver, Units
cfg = Config.load("calib/ik_real_long.json")
drv = LeRobotDriver(cfg, Units.from_config(cfg)); drv.connect(); drv.torque_off()
try:
    qs = []
    for _ in range(10):
        qs.append(np.array(drv.read_q(), float)); time.sleep(0.05)
    q = np.mean(qs, 0)
    print("joints, planner frame (deg):", np.round(np.degrees(q), 2).tolist(), " spread", np.round(np.degrees(np.std(qs, 0)), 2).tolist())
    raw = drv.robot.bus.sync_read("Present_Position")
    print("servo readings (LeRobot deg):", {k: round(float(v), 1) for k, v in raw.items()})
    try:
        v = drv.robot.bus.sync_read("Present_Voltage", normalize=False, num_retry=3)
        print("supply voltage (V):", {k: round(x / 10.0, 1) for k, x in v.items()})
    except Exception as e:
        print("voltage read failed:", repr(e)[:120])
    print("config shoulder_lift_min_deg:", cfg.shoulder_lift_min_deg)
finally:
    drv.close()
    print("torque OFF (the arm is limp)")
