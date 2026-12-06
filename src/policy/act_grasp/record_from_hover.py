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
  5. keep it or redo it; then the reset (not recorded, no operator): the setter holds the piece, Enter, the jaw opens,
     and the arm lifts straight up and goes to the ready pose, clear of the cameras, the leader following it
     (--teleop-reset: the operator puts the piece down, opens and lifts clear by hand). IK takes it from there for the
     next episode; a redo first asks the setter to place the piece again.

  python src/policy/act_grasp/record_from_hover.py --leader-port /dev/serial/by-id/<leader> --leader-id <id> \
      --dataset local/act_grasp_v1 --i-am-at-the-robot
  ... --dry-run          # the session, the find and the hover only: no leader, nothing recorded

Run from the repo root of this branch after `source setup/env.sh` (the follower's calibration New.json and the rig's
calib/ik_real.json live here). STOCK follower only. IK, the hand-over and the reset are rate-limited (--max-step-deg
per 1/30 s); the teleop itself runs like lelab's, unlimited (--max-speed-deg-s to limit it; the wrist overloads at
~92 deg/s).
"""

import argparse
import contextlib
import csv
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ikbridge as B  # noqa: E402
import schedule as S  # noqa: E402

TASK = "Pick up the piece"
LABEL_FIELDS = ["episode_index", "schedule_episode", "round", "piece", "color", "square", "offset_5mm", "knight_faces",
                "neighbors", "length_frames", "duration_s", "task", "session_run", "check"]


def label_episode(root, episode_index, row, frames, fps, session_run):
    """Append a saved episode's schedule row to <dataset>/meta/episode_labels.csv (header on a new file), so its labels
    do not rest on the dataset-episode = CSV-row order (format: docs/DATA_20261121.md on branch nov21)."""
    path = Path(root) / "meta" / "episode_labels.csv"
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=LABEL_FIELDS, lineterminator="\n")
        if new:
            w.writeheader()
        w.writerow({**{k: row[k] for k in LABEL_FIELDS[2:9]}, "episode_index": episode_index,
                    "schedule_episode": row["episode"], "length_frames": frames, "duration_s": round(frames / fps, 2),
                    "task": TASK, "session_run": session_run, "check": "recorded"})


def _leader_goal(bus, goal):
    bus.sync_write("Goal_Position", {k.removesuffix(".pos"): v for k, v in goal.items()})


def leader_torque_on(leader):
    """Torque on the leader's own servos where it stands (goal = present first, so it doesn't jump). Returns that goal."""
    goal = leader.get_action()
    _leader_goal(leader.bus, goal)
    leader.bus.enable_torque()
    return goal


@contextlib.contextmanager
def leader_mirrors_ik(session, leader, max_step_deg, out=print):
    """While IK moves the follower, every command it sends goes to the leader too (at most max_step_deg per joint per
    command), so both arms travel to the hover together. The leader's torque stays on afterwards (match_leader).
    Afterwards it says how far the leader is from the arm's last command and how many commands it mirrored."""
    robot = session.driver.robot
    send = robot.send_action
    goal = leader_torque_on(leader)
    last, n = None, 0

    def send_and_mirror(action):
        nonlocal goal, last, n
        sent = send(action)
        last, n = {k: float(v) for k, v in sent.items() if k in goal}, n + 1
        goal = {**goal, **B.clamp_step(last, goal, max_step_deg)}
        _leader_goal(leader.bus, goal)
        return sent

    robot.send_action = send_and_mirror
    try:
        yield
    finally:
        del robot.send_action        # the class's own send_action again
        if last is not None:
            gap = max(B.joint_gaps(leader.get_action(), last, list(last)).values())
            out(f"  leader followed {n} arm commands; now {gap:.0f} deg from the arm" + (" (it catches up at the "
                "hand-over)" if gap > 5 else ""))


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


def auto_reset(session, follower, leader, fps, step_deg, mirror=True, ask=input, out=print):
    """The reset without the operator: the setter takes the piece as the jaw opens, then the arm lifts straight up and goes
    to the ready pose (clear of the cameras), the leader following when `mirror` (it then stays stiff until the next
    hand-over). If a plan fails (nothing moved), the leader goes limp and the operator lifts the arm clear by hand."""
    from real.session import PlanFailed

    ask("  reset: hold the piece, then Enter (the jaw opens and the arm lifts clear) ")
    with leader_mirrors_ik(session, leader, step_deg) if mirror else contextlib.nullcontext():
        follower.open_jaw(fps=fps)
        try:
            B.clear_board(session)
            return
        except PlanFailed as e:
            out(f"  no clear way up ({e}); nothing moved")
    leader.bus.disable_torque()
    teleop(session, follower, leader, fps, 600, prompt="  hold the leader and lift the arm clear by hand, then Enter ")


def teleop(session, follower, leader, fps, seconds, dataset=None, prompt="", features=None, max_speed=None, stop=None,
           on_frame=None):
    """Mirror leader -> follower until Enter (or `seconds`) the way LeRobot's / lelab's own teleop does: as fast as the bus
    allows, the leader's reading sent as it is (no rate limit, LeRobot's relative clamp off). `max_speed` (deg/s, None =
    no limit) puts a per-joint speed limit back. With a dataset, a frame is recorded every 1/fps s: the follower state and
    cameras, then the command sent on that tick; `on_frame(state)` sees each recorded state. `stop` (a callable) ends it
    instead of Enter (the web app). Returns (recorded frames, seconds)."""
    from lerobot.utils.feature_utils import build_dataset_frame

    cfg = follower.robot.config
    rel, cfg.max_relative_target = cfg.max_relative_target, None
    stop = stop or B.KeyWaiter(prompt).pressed
    t0 = last = nxt = time.perf_counter()
    n = 0
    try:
        while not stop() and time.perf_counter() - t0 < seconds:
            session.estop.check()       # Ctrl-C: the arm holds where it is
            now = time.perf_counter()
            rec = dataset is not None and now >= nxt
            if rec:
                state = follower.read()
                obs = {**state, **B.frames(session)}
                if on_frame is not None:
                    on_frame(state)
                nxt = max(nxt + 1.0 / fps, now)          # no burst of frames after a slow tick
            step = math.inf if max_speed is None else max_speed * (now - last)
            last = now
            sent = follower.send(leader.get_action(), step)
            if rec:
                dataset.add_frame({**build_dataset_frame(features, obs, prefix="observation"),
                                   **build_dataset_frame(features, sent, prefix="action"), "task": TASK})
                n += 1
            time.sleep(0.001)
    finally:
        cfg.max_relative_target = rel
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
    ap.add_argument("--max-speed-deg-s", type=float,
                    help="teleop speed limit per joint (default none, like lelab; the wrist overloads at ~90 deg/s)")
    ap.add_argument("--episode-s", type=float, default=20.0, help="cap per recorded episode")
    ap.add_argument("--max-step-deg", type=float, default=1.5)
    ap.add_argument("--tol-deg", type=float, default=6.0, help="hand-over: leader within this of the follower, per joint")
    ap.add_argument("--tol-grip", type=float, default=15.0, help="hand-over tolerance for the gripper (0..100 units)")
    ap.add_argument("--manual-match", action="store_true",
                    help="hand-over: the operator matches the leader by hand (default: the leader drives itself there)")
    ap.add_argument("--teleop-reset", action="store_true",
                    help="the operator does the reset by hand (put down, open, lift clear) instead of the automatic one")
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
                if "offset_mm" not in p and input(f"  place it on {row['square']}, then Enter to look again "
                                                  "(c = hover over the square centre anyway) ").strip().lower() != "c":
                    continue
                mirror = leader is not None and not a.manual_match
                if mirror:
                    print("  hands off the leader: it moves with the arm")
                try:
                    with leader_mirrors_ik(s, leader, a.leader_step_deg) if mirror else contextlib.nullcontext():
                        follower.close_jaw(a.fps)          # the hover keeps the jaw as the reset left it
                        B.hover_over(s, p, wrist=True if a.wrist else None)
                except Exception as e:                     # noqa: BLE001
                    if not B.nothing_moved(e):
                        raise
                    follower.hold()
                    if input(f"  IK could not hover there, nothing moved ({str(e)[:160]}).\n  nudge the piece "
                             "toward the square centre, then Enter to try again (q = quit) ").strip().lower() == "q":
                        return
                    continue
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
                                 "  RECORDING: grasp, lift ~5 cm, hold still, then Enter ", feats, a.max_speed_deg_s)
                keep = input(f"  {n} frames, {secs:.1f} s ({n / max(secs, 1e-6):.1f} fps). keep? [Y = keep / r = redo] "
                             ).strip().lower()
                if keep in ("", "y"):
                    dataset.save_episode()
                    ep = dataset.num_episodes - 1
                    label_episode(dataset.root, ep, row, n, a.fps, Path(s.rec.dir).name if s.rec else "")
                    s.event("episode_saved", dataset=a.dataset, episode_index=ep, schedule_episode=int(row["episode"]),
                            piece=row["piece"], color=row["color"], square=row["square"])
                    print(f"  saved as dataset episode {ep} (CSV {row['episode']})")
                else:
                    dataset.clear_episode_buffer()
                if a.teleop_reset:
                    teleop(s, follower, leader, a.fps, 600, max_speed=a.max_speed_deg_s,
                           prompt="  reset (not recorded): put it down where the row says, open, lift clear, Enter ")
                else:
                    auto_reset(s, follower, leader, a.fps, a.leader_step_deg, mirror)
                follower.hold()
                if keep in ("", "y"):
                    break
                print("  redo: same row, from the IK hover again")
                if not a.teleop_reset:
                    input("  place it again as the row says, then Enter ")
    finally:
        if dataset is not None:
            dataset.finalize()
        if leader is not None:
            leader.disconnect()
        s.close()     # torque stays on


if __name__ == "__main__":
    main()
