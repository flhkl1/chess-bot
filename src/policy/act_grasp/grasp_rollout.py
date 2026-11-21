"""Run the trained grasp policy (ACT or SmolVLA) on the real follower from where it stands now: the hover above a
square, left there by IK or by teleop. Stops when the piece is grasped and lifted, then holds the pose (torque stays on)
so IK can take over. Logs each test try for PROTOCOL.md section 7.

Three stages, like the repo's other real-arm tools (a person must be at the robot for the live one):
  python src/policy/act_grasp/grasp_rollout.py --policy outputs/act_grasp/full/checkpoints/last/pretrained_model \
      --port /dev/ttyACM0 --id follower --wrist 2 --overhead 0 --dry-run          # actions printed, nothing sent
                                     # (it does connect: torque goes on and the arm holds where it is)
  ... --i-am-at-the-robot --trial 7                                                # live, logs eval trial 7

STOCK follower only. The long follower (id containing "long") is refused: LeRobot's stock joint centring drives its
shoulder ~21 deg off (AGENTS.md).

When it stops (no forward kinematics needed):
  grasped = the gripper is commanded more closed than it gets for 0.2 s (blocked by the piece) after closing at least
            10 units from where it started;
  lifted  = after the grasp, shoulder_lift + elbow_flex + wrist_flex together moved at least 4 deg;
  done    = grasped and lifted and every arm joint still (within 1.5 deg) for 0.5 s. The demos end with a ~1 s hold.
Otherwise it stops at --max-s (timeout) or Ctrl-C (stopped). In every case the arm holds its last pose.

Which way is "closed" depends on the calibration: check_dataset.py prints it from the demos (--closed-is low|high).

Hand-off with IK: only one program can own the serial port. IK must exit with torque ON at the hover (the arm holding),
then this script connects. This script also exits with torque on. Confirm the IK runner does that before chaining.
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
    """Decides when the grasp is over from joint readings and commands only. Units: LeRobot follower degrees, gripper
    0..100. Feed it once per control tick."""

    def __init__(self, fps, closed_is="low", block_margin=3.0, block_s=0.2, min_close=10.0, lift_deg=4.0,
                 still_deg=1.5, still_s=0.5):
        self.sign = -1.0 if closed_is == "low" else 1.0      # +1 along the closing direction
        self.block_margin, self.min_close, self.lift_deg, self.still_deg = block_margin, min_close, lift_deg, still_deg
        self.n_block = max(1, int(round(block_s * fps)))
        self.n_still = max(2, int(round(still_s * fps)))
        self.grip0 = None
        self.blocked = 0
        self.grasp_state = None   # arm joints at the moment of the grasp
        self.history = []         # recent arm joint vectors (for stillness)

    @property
    def grasped(self):
        return self.grasp_state is not None

    def update(self, state, action):
        """state, action: {"<joint>.pos": value}. Returns 'running' or 'done'."""
        g, gc = state["gripper.pos"], action["gripper.pos"]
        if self.grip0 is None:
            self.grip0 = g
        arm = [state[f"{j}.pos"] for j in ARM]
        self.history = (self.history + [arm])[-self.n_still:]
        if not self.grasped:
            closed_by = self.sign * (g - self.grip0)                  # how far it has closed since the start
            commanded_past = self.sign * (gc - g) > self.block_margin  # asked to close further than it gets
            self.blocked = self.blocked + 1 if (commanded_past and closed_by >= self.min_close) else 0
            if self.blocked >= self.n_block:
                self.grasp_state = dict(zip(ARM, arm, strict=True))
            return "running"
        lifted = sum(abs(state[f"{j}.pos"] - self.grasp_state[j]) for j in LIFT_JOINTS) >= self.lift_deg
        still = len(self.history) >= self.n_still and all(
            max(col) - min(col) <= self.still_deg for col in zip(*self.history, strict=True))
        return "done" if (lifted and still) else "running"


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
    robot.connect()
    feats = combine_feature_dicts(hw_to_dataset_features(robot.action_features, "action", True),
                                  hw_to_dataset_features(robot.observation_features, "observation", True))
    det = GraspDoneDetector(a.fps, closed_is=a.closed_is)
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
                robot.send_action(action)
                if det.update(state, action) == "done":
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
    robot.disconnect()   # torque stays on: disable_torque_on_disconnect=False
    if a.dry_run:
        print(f"dry run: {ticks} ticks at {hz:.1f} Hz, nothing sent")
        return None
    return ask_result(row, outcome, seconds, a.policy, a.log)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", required=True, help="a checkpoint's pretrained_model folder")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--id", default="follower", help="the follower's LeRobot calibration id (the one used to record)")
    ap.add_argument("--wrist", default="2")
    ap.add_argument("--overhead", default="0")
    ap.add_argument("--cam-width", type=int, default=640, help="must match the recording")
    ap.add_argument("--cam-height", type=int, default=480)
    ap.add_argument("--cam-fps", type=int, default=30)
    ap.add_argument("--fps", type=float, default=30.0, help="control rate; the dataset's fps")
    ap.add_argument("--task", default="Pick up the piece", help="the dataset's task string (SmolVLA reads it)")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--temporal-ensemble", type=float, default=0.01,
                    help="ACT only: temporal ensembling coefficient (ACT paper: 0.01); 0 = run chunks open loop")
    ap.add_argument("--closed-is", choices=["low", "high"], default="low", help="see check_dataset.py's output")
    ap.add_argument("--max-step-deg", type=float, default=5.0, help="LeRobot max_relative_target per tick")
    ap.add_argument("--max-s", type=float, default=20.0)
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
