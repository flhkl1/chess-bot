"""Run the trained grasp policy (ACT or SmolVLA) on the real follower from where it stands now: the hover above a
square, left there by IK or by teleop. Stops when the piece is grasped and lifted, then holds the pose (torque stays on)
so IK can take over. Logs each test try for PROTOCOL.md section 7.

Three stages, like the repo's other real-arm tools (a person must be at the robot for the live one). The camera paths
and id below are Jack's rig of 2026-11-21 (calib/ik_real.json on branch nov21):
  W=/dev/v4l/by-id/usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0
  O=/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0
  python src/policy/act_grasp/grasp_rollout.py --policy outputs/act_grasp/full/checkpoints/last/pretrained_model \
      --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91027328-if00 --id New --wrist $W --overhead $O --dry-run
  ... --i-am-at-the-robot --trial 7                                                # live, logs eval trial 7
--dry-run connects (torque stays or goes on, the arm holds where it is), runs the policy, prints, sends nothing.

STOCK follower only. The long follower (id containing "long") is refused: LeRobot's stock joint centring drives its
shoulder ~21 deg off (AGENTS.md).

Connecting never drops the arm. LeRobot's own connect() turns torque OFF on every servo while it rewrites their
settings, so an arm holding the hover would fall (it happened on 2026-11-21, docs/NOV21.md on branch nov21). This script
connects the way the IK runner's LeRobotDriver does: if any servo has torque on, keep it on and skip the rewrite; goals
are set to the present position before any torque comes on.

Speed: LeRobot's max_relative_target caps each tick's step (default 1.5 deg at 30 Hz = 45 deg/s). The stock arm's wrist
overloads and switches its torque off at ~92 deg/s under load (NOV21.md "Full speed broke the wrist").

Squeeze: the gripper is position controlled, so it squeezes in proportion to how far the command is past the piece
(the queen shot out of the jaws on 2026-11-21). Once the jaw meets the piece (it stops following the closing command:
moving at < 40% of the commanded speed for 2 ticks after closing >= 1.5 units), the gripper command is held at the
contact reading + --squeeze units for the rest of the run, whatever the policy asks.

When it stops (no forward kinematics needed):
  grasped = jaw contact (above), after closing at least 3 units from where it started;
  lifted  = after the grasp, shoulder_lift + elbow_flex + wrist_flex together moved at least 4 deg;
  done    = grasped and lifted and every arm joint still (within 1.5 deg) for 0.5 s. The demos end with a ~1 s hold.
Otherwise it stops at --max-s (timeout) or Ctrl-C (stopped). In every case the arm holds its last pose.

Which way is "closed" depends on the calibration: check_dataset.py prints it from the demos (--closed-is low|high).

Hand-off with IK: only one program can own the serial port. With `confirm_real: false` (calib/ik_real.json on nov21)
the IK runner exits with torque on. Note it ends its moves at the parking pose, not at a hover: a hover-and-exit
command for the hand-off does not exist yet.
"""

import argparse
import csv
import datetime
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE))

ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
LIFT_JOINTS = ["shoulder_lift", "elbow_flex", "wrist_flex"]
EVAL_LOG = ROOT / "results" / "act_grasp" / "eval_log.csv"
EVAL_FIELDS = ["time", "policy", "trial", "kind", "piece", "color", "square", "offset_5mm", "neighbors", "outcome_auto",
               "seconds", "success", "failure", "notes"]
FAILURES = {"m": "missed", "k": "knocked over", "d": "dropped", "n": "hit a neighbour", "o": "other"}


class GraspDoneDetector:
    """Jaw contact, the squeeze hold, and when the grasp is over, from joint readings and commands only.
    Units: LeRobot follower degrees, gripper 0..100. Feed it once per control tick; send the gripper value it returns.
    The contact rule is the IK runner's (nov21 replay.py): the jaw follows the closing command at < 40% of its speed
    for 2 ticks, counted only after it has closed >= 1.5 units (the servo starts a tick or two late)."""

    def __init__(self, fps, closed_is="low", squeeze=2.0, contact_min_close=1.5, contact_ratio=0.4, contact_ticks=2,
                 lead_margin=1.0, min_close=3.0, lift_deg=4.0, still_deg=1.5, still_s=0.5):
        self.sign = -1.0 if closed_is == "low" else 1.0      # +1 along the closing direction
        self.squeeze, self.contact_min_close, self.contact_ratio = squeeze, contact_min_close, contact_ratio
        self.contact_ticks, self.lead_margin, self.min_close = contact_ticks, lead_margin, min_close
        self.lift_deg, self.still_deg = lift_deg, still_deg
        self.n_still = max(2, int(round(still_s * fps)))
        self.grip0 = self.prev_g = self.prev_gc = None
        self.slow = 0
        self.contact = None       # gripper reading at contact
        self.grasp_state = None   # arm joints at the moment of the grasp
        self.history = []         # recent arm joint vectors (for stillness)

    @property
    def grasped(self):
        return self.grasp_state is not None

    def hold_value(self):
        """The gripper command while holding a piece: contact + squeeze, along the closing direction."""
        return self.contact + self.sign * self.squeeze

    def update(self, state, action):
        """state, action: {"<joint>.pos": value}. Returns (status 'running' | 'done', gripper command to send)."""
        g, gc = state["gripper.pos"], action["gripper.pos"]
        if self.grip0 is None:
            self.grip0, self.prev_g, self.prev_gc = g, g, gc
        arm = [state[f"{j}.pos"] for j in ARM]
        self.history = (self.history + [arm])[-self.n_still:]
        if self.contact is None:
            closed_by = self.sign * (g - self.grip0)
            lead = self.sign * (gc - g)                                    # command ahead of the jaw, closing
            jaw_speed = self.sign * (g - self.prev_g)
            cmd_speed = max(self.sign * (gc - self.prev_gc), 0.5)          # a still command counts as slow closing
            slow = closed_by >= self.contact_min_close and lead > self.lead_margin and \
                jaw_speed < self.contact_ratio * cmd_speed
            self.slow = self.slow + 1 if slow else 0
            if self.slow >= self.contact_ticks:
                self.contact = g
                if closed_by >= self.min_close:
                    self.grasp_state = dict(zip(ARM, arm, strict=True))
        self.prev_g, self.prev_gc = g, gc
        if self.contact is None:
            return "running", gc
        cmd = self.hold_value()
        if not self.grasped:
            return "running", cmd
        lifted = sum(abs(state[f"{j}.pos"] - self.grasp_state[j]) for j in LIFT_JOINTS) >= self.lift_deg
        still = len(self.history) >= self.n_still and all(
            max(col) - min(col) <= self.still_deg for col in zip(*self.history, strict=True))
        return ("done" if (lifted and still) else "running"), cmd


def load_policy(path, device, temporal_ensemble):
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies import get_policy_class, make_pre_post_processors

    cfg = PreTrainedConfig.from_pretrained(path)
    cfg.pretrained_path = str(path)
    cfg.device = device
    if cfg.type == "act" and temporal_ensemble:
        # ACT paper's inference: query every tick, blend overlapping chunks (more reactive than open-loop chunks).
        cfg.temporal_ensemble_coeff = temporal_ensemble
        cfg.n_action_steps = 1
    policy = get_policy_class(cfg.type).from_pretrained(str(path), config=cfg)
    policy.eval()
    pre, post = make_pre_post_processors(policy_cfg=cfg, pretrained_path=str(path),
                                         preprocessor_overrides={"device_processor": {"device": device}})
    return policy, pre, post, cfg


def make_robot(a):
    from lerobot.cameras.opencv import OpenCVCameraConfig
    from lerobot.robots.so_follower.config_so_follower import SO101FollowerConfig
    from lerobot.robots.utils import make_robot_from_config

    def cam(src):
        return OpenCVCameraConfig(index_or_path=int(src) if str(src).isdigit() else src,
                                  width=a.cam_width, height=a.cam_height, fps=a.cam_fps)
    cams = {"wrist": cam(a.wrist), "overhead": cam(a.overhead)}
    cfg = SO101FollowerConfig(port=a.port, id=a.id, cameras=cams, max_relative_target=a.max_step_deg,
                              disable_torque_on_disconnect=False)   # keep holding the pose for the IK hand-off
    return make_robot_from_config(cfg)


def safe_connect(robot, retries=3):
    """Connect without dropping a holding arm (copied from the IK runner's LeRobotDriver.connect on branch nov21).
    LeRobot's robot.connect() runs configure(), which turns torque OFF on every servo first. Instead: open the bus, set
    every goal to the present position, keep torque where it is on and turn it on elsewhere; only a fully limp arm
    gets configure() (harmless then), retried because single packets get lost on this bus. Then the cameras."""
    bus = robot.bus
    bus.connect()
    if not robot.is_calibrated:
        bus.disconnect(disable_torque=False)
        raise SystemExit("the servos' calibration does not match the LeRobot calibration file for this --id")

    def hold():
        bus.sync_write("Goal_Position", bus.sync_read("Present_Position"))

    on = {m: int(v) for m, v in bus.sync_read("Torque_Enable", normalize=False, num_retry=retries).items()}
    hold()
    if any(on.values()):
        off = [m for m, v in on.items() if not v]
        if off:
            bus.enable_torque(off, num_retry=retries)
    else:
        for attempt in range(retries):
            try:
                robot.configure()
                break
            except ConnectionError:
                if attempt == retries - 1:
                    raise
                time.sleep(0.2)
        hold()
    for cam in robot.cameras.values():
        cam.connect()
    return on


def eval_row(trial):
    if trial is None:
        return {}
    import schedule as S

    with open(S.EVAL_SCHEDULE, newline="") as f:
        for r in csv.DictReader(f):
            if int(r["trial"]) == trial:
                return r
    raise SystemExit(f"trial {trial} is not in {S.EVAL_SCHEDULE}")


def ask_result(row, outcome, seconds, policy, log_path, ask=input):
    print(f"  stopped: {outcome} after {seconds:.1f} s")
    ok = ask("  success (piece up >= 2 cm, held 2 s, no neighbour moved)? [y/n] ").strip().lower().startswith("y")
    fail = ""
    if not ok:
        k = ask("  failure: m=missed k=knocked over d=dropped n=hit a neighbour o=other: ").strip().lower()[:1]
        fail = FAILURES.get(k, "other")
    notes = ask("  notes (Enter to skip): ").strip()
    rec = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "policy": str(policy),
           "trial": row.get("trial", ""), "kind": row.get("kind", ""), "piece": row.get("piece", ""),
           "color": row.get("color", ""), "square": row.get("square", ""), "offset_5mm": row.get("offset_5mm", ""),
           "neighbors": row.get("neighbors", ""), "outcome_auto": outcome, "seconds": f"{seconds:.1f}",
           "success": int(ok), "failure": fail, "notes": notes}
    log_path = Path(log_path)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    new = not log_path.exists()
    with open(log_path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=EVAL_FIELDS)
        if new:
            w.writeheader()
        w.writerow(rec)
    print(f"  logged to {log_path}")
    return rec


def run(a):
    import torch
    from lerobot.common.control_utils import predict_action
    from lerobot.policies.utils import make_robot_action
    from lerobot.utils.feature_utils import build_dataset_frame, combine_feature_dicts, hw_to_dataset_features
    from lerobot.utils.robot_utils import precise_sleep

    row = eval_row(a.trial)
    if row:
        print(f"trial {row['trial']} ({row['kind']} square): {row['color']} {row['piece']} on {row['square']}, "
              f"offset {row['offset_5mm']}, neighbours {row['neighbors']}"
              + (f", knight faces {row['knight_faces']}" if row.get("knight_faces") else ""))
    print("loading the policy ...", flush=True)
    policy, pre, post, cfg = load_policy(a.policy, a.device, a.temporal_ensemble)
    robot = make_robot(a)
    on = safe_connect(robot)
    print("connected; torque was " + ("on: kept, arm holding" if any(on.values()) else "off: arm was limp, now on"))
    feats = combine_feature_dicts(hw_to_dataset_features(robot.action_features, "action", True),
                                  hw_to_dataset_features(robot.observation_features, "observation", True))
    det = GraspDoneDetector(a.fps, closed_is=a.closed_is, squeeze=a.squeeze)
    device = torch.device(a.device)
    policy.reset()
    pre.reset()
    post.reset()
    if a.i_am_at_the_robot:
        input("arm at the hover, hand on the power switch. Enter to start (Ctrl-C stops and holds) ")
    t0, outcome, ticks = time.perf_counter(), "timeout", 0
    try:
        while time.perf_counter() - t0 < a.max_s:
            t_tick = time.perf_counter()
            obs = robot.get_observation()
            frame = build_dataset_frame(feats, obs, prefix="observation")
            act_t = predict_action(frame, policy, device, pre, post, cfg.use_amp, task=a.task, robot_type=robot.name)
            action = make_robot_action(act_t, feats)
            state = {k: float(v) for k, v in obs.items() if k.endswith(".pos")}
            if a.dry_run:
                if ticks % max(1, int(a.fps // 2)) == 0:
                    print("  " + " ".join(f"{k.split('.')[0][:6]} {state[k]:6.1f}->{action[k]:6.1f}" for k in action))
            else:
                status, action["gripper.pos"] = det.update(state, action)   # holds the jaw at contact + squeeze
                robot.send_action(action)
                if status == "done":
                    outcome = "grasped"
                    break
            ticks += 1
            precise_sleep(max(0.0, 1.0 / a.fps - (time.perf_counter() - t_tick)))
    except KeyboardInterrupt:
        outcome = "stopped"
    seconds = time.perf_counter() - t0
    hz = ticks / max(seconds, 1e-6)
    if hz < 0.8 * a.fps:
        print(f"WARNING: ran at {hz:.1f} Hz, below {a.fps:g}: the policy is too slow for this device "
              "(try --temporal-ensemble 0 for ACT, or a GPU)")
    rec = None
    if a.dry_run:
        print(f"dry run: {ticks} ticks at {hz:.1f} Hz, nothing sent")
    else:
        rec = ask_result(row, outcome, seconds, a.policy, a.log)
    if a.limp_after:
        input("support the arm with your hand (it goes LIMP, the piece drops), then Enter to switch torque off ")
        robot.bus.disable_torque(num_retry=3)
    robot.disconnect()   # otherwise torque stays on: disable_torque_on_disconnect=False
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", required=True, help="a checkpoint's pretrained_model folder")
    ap.add_argument("--port", required=True, help="the follower's serial port (Jack's rig: /dev/serial/by-id/...)")
    ap.add_argument("--id", required=True, help="the follower's LeRobot calibration id used to record (Jack's rig: New)")
    ap.add_argument("--wrist", required=True, help="wrist camera index or /dev/v4l/by-id/... path, as recorded")
    ap.add_argument("--overhead", required=True, help="overhead camera index or path, as recorded")
    ap.add_argument("--cam-width", type=int, default=640, help="must match the recording")
    ap.add_argument("--cam-height", type=int, default=480)
    ap.add_argument("--cam-fps", type=int, default=30)
    ap.add_argument("--fps", type=float, default=30.0, help="control rate; the dataset's fps")
    ap.add_argument("--task", default="Pick up the piece", help="the dataset's task string (SmolVLA reads it)")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--temporal-ensemble", type=float, default=0.01,
                    help="ACT only: temporal ensembling coefficient (ACT paper: 0.01); 0 = run chunks open loop")
    ap.add_argument("--closed-is", choices=["low", "high"], default="low", help="see check_dataset.py's output")
    ap.add_argument("--max-step-deg", type=float, default=1.5,
                    help="LeRobot max_relative_target per tick (1.5 at 30 Hz = 45 deg/s; the wrist overloads at ~92)")
    ap.add_argument("--squeeze", type=float, default=2.0,
                    help="gripper units (0..100) past the contact reading to hold while carrying; small = gentle")
    ap.add_argument("--max-s", type=float, default=20.0)
    ap.add_argument("--limp-after", action="store_true",
                    help="after the try, switch torque off (you support the arm) so the next try can start from a "
                         "hand-held hover")
    ap.add_argument("--trial", type=int, help="eval trial number from docs/act_teleop/eval_schedule.csv")
    ap.add_argument("--log", default=str(EVAL_LOG))
    stage = ap.add_mutually_exclusive_group(required=True)
    stage.add_argument("--dry-run", action="store_true", help="connect and run the policy, send nothing")
    stage.add_argument("--i-am-at-the-robot", action="store_true", help="live: the arm moves")
    a = ap.parse_args(argv)
    if "long" in a.id.lower():
        raise SystemExit(f"refusing --id {a.id}: this tool is for the STOCK follower only (AGENTS.md hard rule)")
    run(a)


if __name__ == "__main__":
    main()
