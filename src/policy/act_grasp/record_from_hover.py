"""Record grasp demos that start from the IK hover (docs/act_teleop/PROTOCOL.md).

Per episode, in one session on the real arm:
  1. the setter places the piece as the schedule row says, Enter;
  2. IK finds it with the fixed cameras (YOLO + measured sizes), hovers the closed jaw over it (wrist re-centring only if
     wrist_refine is on), then HOLDS there (the same start the policy will get);
  3. hand-over: the leader moves with the arm during the IK hover (its own servos get every command IK sends, rate-
     limited; hands off meanwhile), finishes the way to the follower's pose, holds there until the operator has it in
     hand (Enter), and goes limp the moment teleop starts (--manual-match: the operator matches it by hand). Either way
     teleop starts only when every joint is within tolerance (live gaps printed), so the follower never jumps;
  4. recording: the operator opens, descends, grips (close to contact only), lifts ~5 cm, holds still, then Enter;
  5. keep it or redo it; then the reset (not recorded): put the piece down, open, lift clear, Enter. The follower then
     holds where it is and IK takes it from there for the next episode.

  python src/policy/act_grasp/record_from_hover.py --leader-port /dev/serial/by-id/<leader> --leader-id <id> \
      --dataset local/act_grasp_v1 --i-am-at-the-robot
  ... --dry-run          # the session, the find and the hover only: no leader, nothing recorded

Run from the repo root of this branch after `source setup/env.sh` (the follower's calibration New.json and the rig's
calib/ik_real.json live here). STOCK follower only. The follower is commanded at most --max-step-deg per tick
(1.5 at 30 Hz = 45 deg/s; the wrist overloads at ~92 deg/s).
"""

import argparse
import contextlib
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ikbridge as B  # noqa: E402
import schedule as S  # noqa: E402

TASK = "Pick up the piece"


def _leader_goal(bus, goal):
    bus.sync_write("Goal_Position", {k.removesuffix(".pos"): v for k, v in goal.items()})


def leader_torque_on(leader):
    """Torque on the leader's own servos where it stands (goal = present first, so it doesn't jump). Returns that goal."""
    goal = leader.get_action()
    _leader_goal(leader.bus, goal)
    leader.bus.enable_torque()
    return goal


@contextlib.contextmanager
def leader_mirrors_ik(session, leader, max_step_deg):
    """While IK moves the follower, every command it sends goes to the leader too (at most max_step_deg per joint per
    command), so both arms travel to the hover together. The leader's torque stays on afterwards (match_leader)."""
    robot = session.driver.robot
    send = robot.send_action
    goal = leader_torque_on(leader)

    def send_and_mirror(action):
        nonlocal goal
        sent = send(action)
        goal = {**goal, **B.clamp_step({k: float(v) for k, v in sent.items() if k in goal}, goal, max_step_deg)}
        _leader_goal(leader.bus, goal)
        return sent

    robot.send_action = send_and_mirror
    try:
        yield
    finally:
        del robot.send_action        # the class's own send_action again


def match_leader(leader, follower, fps, max_step_deg, tol_deg, tol_grip, out=print, ask=input, settle_s=0.5,
                 check=lambda: None):
    """Drive the leader's own servos the rest of the way to the follower's pose (at most max_step_deg per joint per tick),
    hold it there until the operator has it in hand (Enter), check the match while it still holds (handover), and only
    then torque off, so it has no time to sag before teleop starts. The follower is not commanded."""
    target = follower.read()
    goal = leader_torque_on(leader)
    try:
        while max(abs(goal[k] - target[k]) for k in target) > 1e-6:
            check()
            goal = B.clamp_step(target, goal, max_step_deg)
            _leader_goal(leader.bus, goal)
            time.sleep(1.0 / fps)
        time.sleep(settle_s)
        ask("  leader at the arm's pose: hold it, then Enter (it goes limp and teleop starts) ")
        handover(follower, leader, tol_deg, tol_grip, fps, out, check)
    finally:
        leader.bus.disable_torque()


def handover(follower, leader, tol_deg, tol_grip, fps, out=print, check=lambda: None):
    """Wait until the leader matches the holding follower. The follower is not commanded meanwhile. `check` raises on an
    e-stop (the session's estop.check: Ctrl-C)."""
    need = max(1, int(0.5 * fps))
    ok, last_print = 0, 0.0
    while True:
        check()
        gaps = B.joint_gaps(leader.get_action(), follower.read())
        ok = ok + 1 if B.matched(gaps, tol_deg, tol_grip) else 0
        if ok >= need:
            out("  matched: teleop on")
            return
        if time.time() - last_print > 0.5:
            out("  match the leader to the arm: " + "  ".join(f"{k.split('.')[0][:6]} {g:5.1f}" for k, g in gaps.items()),
                end="\r")
            last_print = time.time()
        time.sleep(1.0 / fps)


def teleop(session, follower, leader, fps, seconds, dataset=None, prompt="", features=None):
    """Mirror leader -> follower until Enter (or `seconds`). With a dataset, every tick is recorded."""
    from lerobot.utils.feature_utils import build_dataset_frame

    keys = B.KeyWaiter(prompt)
    t0, n = time.perf_counter(), 0
    while not keys.pressed() and time.perf_counter() - t0 < seconds:
        session.estop.check()       # Ctrl-C: the arm holds where it is
        tick = time.perf_counter()
        state = follower.read()
        imgs = B.frames(session) if dataset is not None else None
        sent = follower.send(leader.get_action())
        if dataset is not None:
            obs = {**state, **imgs}
            dataset.add_frame({**build_dataset_frame(features, obs, prefix="observation"),
                               **build_dataset_frame(features, sent, prefix="action"), "task": TASK})
        n += 1
        time.sleep(max(0.0, 1.0 / fps - (time.perf_counter() - tick)))
    return n, time.perf_counter() - t0


def open_dataset(repo_id, fps, features):
    import os

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    root = Path(os.environ.get("HF_LEROBOT_HOME", "data/lerobot")) / repo_id
    if (root / "meta" / "info.json").exists():
        return LeRobotDataset.resume(repo_id, root=root, image_writer_threads=8)
    return LeRobotDataset.create(repo_id, fps, root=root, robot_type="so101_follower", features=features,
                                 use_videos=True, image_writer_threads=8)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", default="local/act_grasp_v1")
    ap.add_argument("--leader-port")
    ap.add_argument("--leader-id")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--episode-s", type=float, default=20.0, help="cap per recorded episode")
    ap.add_argument("--max-step-deg", type=float, default=1.5)
    ap.add_argument("--tol-deg", type=float, default=6.0, help="hand-over: leader within this of the follower, per joint")
    ap.add_argument("--tol-grip", type=float, default=15.0, help="hand-over tolerance for the gripper (0..100 units)")
    ap.add_argument("--manual-match", action="store_true",
                    help="hand-over: the operator matches the leader by hand (default: the leader drives itself there)")
    ap.add_argument("--leader-step-deg", type=float, default=1.0,
                    help="leader's own move to the arm's pose: max deg per joint per tick (1.0 at 30 Hz = 30 deg/s)")
    ap.add_argument("--wrist", action="store_true",
                    help="also re-centre with the wrist camera (default: wrist_refine in calib/ik_real.json, false now)")
    ap.add_argument("--slow", action="store_true", help="IK moves at x0.25")
    ap.add_argument("--episode", type=int, help="CSV episode to start at (default: the dataset's next one)")
    stage = ap.add_mutually_exclusive_group(required=True)
    stage.add_argument("--dry-run", action="store_true", help="find + hover only; no leader, nothing recorded")
    stage.add_argument("--i-am-at-the-robot", action="store_true", help="live recording")
    a = ap.parse_args(argv)
    if a.i_am_at_the_robot and not (a.leader_port and a.leader_id):
        ap.error("recording needs --leader-port and --leader-id")

    rows = S.load()
    feats = dataset = leader = None
    if a.i_am_at_the_robot:
        from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

        feats = B.features()
        dataset = open_dataset(a.dataset, int(a.fps), feats)
        leader = SO101Leader(SO101LeaderConfig(port=a.leader_port, id=a.leader_id))
        leader.connect()
    start = (a.episode or (dataset.num_episodes + 1 if dataset is not None else 1)) - 1
    s = B.open_session(slow=a.slow)
    try:
        follower = B.Follower(s, a.max_step_deg)
        for row in rows[start:]:
            print(f"\nCSV episode {row['episode']}: {row['color']} {row['piece']} on {row['square']}, offset "
                  f"{row['offset_5mm']}, neighbours {row['neighbors']}"
                  + (f", knight faces {row['knight_faces']}" if row["knight_faces"] else ""))
            if input("  place it, then Enter (q = quit) ").strip().lower() == "q":
                break
            while True:                       # a redo starts again from the IK hover, so every demo starts the same way
                p = B.find_piece(s, row["square"], row["piece"])
                mirror = leader is not None and not a.manual_match
                if mirror:
                    print("  hands off the leader: it moves with the arm")
                with leader_mirrors_ik(s, leader, a.leader_step_deg) if mirror else contextlib.nullcontext():
                    follower.close_jaw(a.fps)          # the hover keeps the jaw as the reset left it
                    B.hover_over(s, p, wrist=True if a.wrist else None)
                follower.hold()
                if a.dry_run:
                    input("  dry run: the arm holds at the hover. Enter for the next row ")
                    break
                if mirror:
                    match_leader(leader, follower, a.fps, a.leader_step_deg, a.tol_deg, a.tol_grip,
                                 check=s.estop.check)
                else:
                    handover(follower, leader, a.tol_deg, a.tol_grip, a.fps, check=s.estop.check)
                n, secs = teleop(s, follower, leader, a.fps, a.episode_s, dataset,
                                 "  RECORDING: grasp, lift ~5 cm, hold still, then Enter ", feats)
                keep = input(f"  {n} frames, {secs:.1f} s. keep? [Y = keep / r = redo] ").strip().lower()
                if keep in ("", "y"):
                    dataset.save_episode()
                    print(f"  saved as dataset episode {dataset.num_episodes - 1} (CSV {row['episode']})")
                else:
                    dataset.clear_episode_buffer()
                teleop(s, follower, leader, a.fps, 600,
                       prompt="  reset (not recorded): put it down where the row says, open, lift clear, Enter ")
                follower.hold()
                if keep in ("", "y"):
                    break
                print("  redo: same row, from the IK hover again")
    finally:
        if dataset is not None:
            dataset.finalize()
        if leader is not None:
            leader.disconnect()
        s.close()     # torque stays on


if __name__ == "__main__":
    main()
