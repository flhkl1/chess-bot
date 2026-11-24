"""Run the trained grasp policy (ACT or SmolVLA) on the real arm, starting from the IK hover: the fixed cameras find
the piece (YOLO + measured sizes), IK hovers the closed jaw over it (re-centring with the wrist camera only if wrist_refine is on), then the
policy grasps and lifts. It stops when the piece is grasped, lifted and held still, and the arm keeps holding (torque
on). Logs each test try for PROTOCOL.md section 7. Uses the same session, cameras and image size as
record_from_hover.py, so the policy sees what the demos saw.

  python src/policy/act_grasp/grasp_rollout.py --policy outputs/act_grasp/full/checkpoints/last/pretrained_model \
      --trial 7 --dry-run               # find + hover, then the policy runs but nothing is sent
  ... --trial 7 --i-am-at-the-robot     # live; the trial's square and piece come from eval_schedule.csv
  ... --square d5 --piece queen --i-am-at-the-robot

Run from the repo root of this branch after `source setup/env.sh`. STOCK follower only (the runner's config).

Speed: every command moves each joint at most --max-step-deg per tick (1.5 at 30 Hz = 45 deg/s); the stock arm's
wrist overloads and switches its torque off at ~92 deg/s under load (docs/NOV21.md "Full speed broke the wrist").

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

Not done yet: IK carrying the grasped piece on to its target square (the runner's planner starts every move from the
parking pose with an empty jaw). For now the try ends with the piece held in the air.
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
    import ikbridge as B
    import torch
    from lerobot.common.control_utils import predict_action
    from lerobot.policies.utils import make_robot_action
    from lerobot.utils.feature_utils import build_dataset_frame

    row = eval_row(a.trial)
    square = a.square or row.get("square")
    piece = a.piece or row.get("piece")
    if not square:
        raise SystemExit("give --trial N (eval_schedule.csv) or --square SQ [--piece TYPE]")
    if row:
        print(f"trial {row['trial']} ({row['kind']} square): {row['color']} {row['piece']} on {row['square']}, "
              f"offset {row['offset_5mm']}, neighbours {row['neighbors']}"
              + (f", knight faces {row['knight_faces']}" if row.get("knight_faces") else ""))
    print("loading the policy ...", flush=True)
    policy, pre, post, cfg = load_policy(a.policy, a.device, a.temporal_ensemble)
    feats = B.features()
    s = B.open_session(slow=a.slow)
    rec = None
    try:
        p = B.find_piece(s, square, piece)
        follower = B.Follower(s, a.max_step_deg)
        follower.close_jaw(a.fps)          # the hover keeps the jaw where it is; the demos all start closed
        B.hover_over(s, p, wrist=True if a.wrist else None)
        follower.hold()
        det = GraspDoneDetector(a.fps, closed_is=a.closed_is, squeeze=a.squeeze)
        device = torch.device(a.device)
        policy.reset()
        pre.reset()
        post.reset()
        if a.i_am_at_the_robot:
            input("at the hover. Hand on the power switch. Enter to start the policy (Ctrl-C stops and holds) ")
        t0, outcome, ticks = time.perf_counter(), "timeout", 0
        try:
            while time.perf_counter() - t0 < a.max_s:
                t_tick = time.perf_counter()
                state = follower.read()
                frame = build_dataset_frame(feats, {**state, **B.frames(s)}, prefix="observation")
                act_t = predict_action(frame, policy, device, pre, post, cfg.use_amp, task=a.task,
                                       robot_type="so101_follower")
                action = make_robot_action(act_t, feats)
                if a.dry_run:
                    if ticks % max(1, int(a.fps // 2)) == 0:
                        print("  " + " ".join(f"{k.split('.')[0][:6]} {state[k]:6.1f}->{action[k]:6.1f}" for k in action))
                else:
                    status, action["gripper.pos"] = det.update(state, action)   # holds the jaw at contact + squeeze
                    follower.send(action)
                    if status == "done":
                        outcome = "grasped"
                        break
                ticks += 1
                time.sleep(max(0.0, 1.0 / a.fps - (time.perf_counter() - t_tick)))
        except KeyboardInterrupt:
            outcome = "stopped"
            follower.hold()
        seconds = time.perf_counter() - t0
        hz = ticks / max(seconds, 1e-6)
        if hz < 0.8 * a.fps:
            print(f"WARNING: ran at {hz:.1f} Hz, below {a.fps:g}: the policy is too slow for this device "
                  "(try --temporal-ensemble 0 for ACT, or a GPU)")
        if a.dry_run:
            print(f"dry run: {ticks} ticks at {hz:.1f} Hz, nothing sent")
        else:
            rec = ask_result(row, outcome, seconds, a.policy, a.log)
    finally:
        s.close()     # torque stays on
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", required=True, help="a checkpoint's pretrained_model folder")
    ap.add_argument("--trial", type=int, help="eval trial number from docs/act_teleop/eval_schedule.csv")
    ap.add_argument("--square", help="pick from this square (overrides the trial's)")
    ap.add_argument("--piece", help="piece type on it, e.g. queen (overrides the trial's / the detector's)")
    ap.add_argument("--fps", type=float, default=30.0, help="control rate; the dataset's fps")
    ap.add_argument("--task", default="Pick up the piece", help="the dataset's task string (SmolVLA reads it)")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--temporal-ensemble", type=float, default=0.01,
                    help="ACT only: temporal ensembling coefficient (ACT paper: 0.01); 0 = run chunks open loop")
    ap.add_argument("--closed-is", choices=["low", "high"], default="low", help="see check_dataset.py's output")
    ap.add_argument("--max-step-deg", type=float, default=1.5,
                    help="per joint per tick (1.5 at 30 Hz = 45 deg/s; the wrist overloads at ~92)")
    ap.add_argument("--squeeze", type=float, default=2.0,
                    help="gripper units (0..100) past the contact reading to hold while carrying; small = gentle")
    ap.add_argument("--max-s", type=float, default=20.0)
    ap.add_argument("--wrist", action="store_true",
                    help="also re-centre with the wrist camera (default: wrist_refine in calib/ik_real.json, false now)")
    ap.add_argument("--slow", action="store_true", help="IK moves at x0.25")
    ap.add_argument("--log", default=str(EVAL_LOG))
    stage = ap.add_mutually_exclusive_group(required=True)
    stage.add_argument("--dry-run", action="store_true", help="find + hover, run the policy, send nothing")
    stage.add_argument("--i-am-at-the-robot", action="store_true", help="live: the arm moves")
    run(ap.parse_args(argv))


if __name__ == "__main__":
    main()
