#!/usr/bin/env python3
"""Record LeRobot datasets with a stock leader driving the LONG follower, through the same offset and clips as teleop_long.py (issue #75, docs/LEADER_STOCK.md).

Use this instead of `lerobot-record` whenever the follower is the long arm. Same staging as teleop_long.py:
  --dry-run                 leader only; prints the follower commands; no follower, no dataset
  --check-only              read-only start check at READY (follower - command per joint, suggested --trim); nothing sent, nothing recorded
  --i-am-at-the-robot       live: records, with a person at the robot

  python record_long.py --leader-port /dev/ttyACM1 --follower-port /dev/ttyACM0 --dataset-repo-id local/my_king_moves --task "Move the king from e2 to b3" \\
      --overhead 0 --wrist 2 --num-episodes 1 --episode-time-s 20 --resume --i-am-at-the-robot

What is recorded (LeRobot v3 layout, features as `lerobot-record` builds them):
  observation.state / observation.images.*  as usual (the follower's present position in ITS calibrated degrees, the cameras);
  action                                     the CORRECTED command that was actually sent to the follower (offset + clips, then LeRobot's max_relative_target), NOT the
                                             raw leader reading that stock lerobot-record would store;
  meta/teleop_long.json                      per episode: the clip events (first 200, with frame index), clip-frame counts per joint, the offsets, trims and limits used.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import teleop_long as T  # noqa: E402

META_NAME = "teleop_long.json"
MAX_EVENTS_PER_EPISODE = 200


def episode_meta(mapper: T.LongFollowerMap, task: str, frames: int, events: list, counts: dict) -> dict:
    return dict(task=task, frames=frames, clip_frames_per_joint=dict(counts),
                clip_events=[dict(frame=f, joint=e.joint, requested_deg=round(e.requested_deg, 3), sent_deg=round(e.sent_deg, 3), reason=e.reason) for f, e in events[:MAX_EVENTS_PER_EPISODE]],
                clip_events_truncated=max(0, len(events) - MAX_EVENTS_PER_EPISODE),
                offsets_deg={m: round(v, 4) for m, v in mapper.offset_deg.items()}, trim_deg={m: float(v) for m, v in mapper.trim_deg.items()},
                follower_bounds_deg={m: [round(x, 3) for x in mapper.deg_bounds(m)] for m in T.ARM}, lift_model_limits_deg=list(mapper.lift_model_limits_deg))


def write_meta(root: Path, episode_index: int, info: dict, header: dict):
    p = Path(root) / "meta" / META_NAME
    d = json.loads(p.read_text()) if p.exists() else {"episodes": {}}
    d.update(header)
    d["episodes"][str(episode_index)] = info
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(d, indent=1))


def record_episode(leader, follower, mapper, dataset, make_frame, task, fps, seconds, log=None, echo=print, clock=time.perf_counter, sleep=time.sleep, check_start=True):
    """One episode. Per frame: observation -> leader action -> mapper (offset + clips) -> follower.send_action -> dataset.add_frame with the SENT command as `action`.
    make_frame(obs, action, task) -> the dataset frame dict. Returns the episode meta; the caller saves the episode."""
    log = log or T.ClipLog(None, echo)
    events, counts, n, t0, next_note = [], {}, 0, clock(), 15.0
    while clock() - t0 < seconds:
        t = clock() - t0
        if t >= next_note:                      # a heartbeat, so a quiet recording does not look stuck
            echo(f"  recording: {seconds - t:.0f} s left in this episode")
            next_note += 15.0
        obs = follower.get_observation()
        cmd, ev = mapper.map(leader.get_action(), t)
        if n == 0 and check_start:
            dev = {m: float(obs[f"{m}.pos"]) - cmd[f"{m}.pos"] for m in T.ARM}
            far = {m: round(v, 1) for m, v in dev.items() if abs(v) > T.START_TOL_DEG}
            if far:
                raise RuntimeError(f"refusing to start: follower is far from the leader's first command (follower - command, deg): {far}. Put both arms in READY and retry.")
        sent = follower.send_action(cmd)
        sent = cmd if sent is None else sent             # the action actually sent (LeRobot may cap it with max_relative_target)
        dataset.add_frame(make_frame(obs, sent, task))
        log.update(ev, t)
        for e in ev:
            events.append((n, e)); counts[e.joint] = counts.get(e.joint, 0) + 1
        n += 1
        sleep(max(0.0, 1.0 / fps - (clock() - t0 - t)))
    return episode_meta(mapper, task, n, events, counts)


def drive(leader, follower, mapper, seconds, fps, log, echo=print, clock=time.perf_counter, sleep=time.sleep):
    """The reset period between episodes: the follower keeps following the leader through the wrapper, nothing is recorded."""
    t0 = clock()
    while clock() - t0 < seconds:
        t = clock() - t0
        cmd, ev = mapper.map(leader.get_action(), t)
        follower.send_action(cmd); log.update(ev, t)
        sleep(max(0.0, 1.0 / fps - (clock() - t0 - t)))


def run_session(leader, follower, mapper, dataset, make_frame, task, num_episodes, fps, episode_time_s, reset_time_s, log, root, header, echo=print, **kw):
    """num_episodes episodes of `task`: record, save, write the clip metadata, reset. Ctrl-C discards the episode in progress and stops."""
    saved = []
    for i in range(num_episodes):
        echo(f"[episode {i + 1}/{num_episodes}] RECORDING NOW for {episode_time_s:g} s: {task}")
        idx = dataset.num_episodes
        try:
            info = record_episode(leader, follower, mapper, dataset, make_frame, task, fps, episode_time_s, log, echo, **kw)
        except KeyboardInterrupt:
            dataset.clear_episode_buffer(); echo("interrupted: the episode in progress was discarded"); break
        dataset.save_episode()
        write_meta(root, idx, info, header)
        saved.append(idx)
        echo(f"[episode {idx}] saved, {info['frames']} frames, clip frames per joint: {info['clip_frames_per_joint'] or 'none'}")
        if i + 1 < num_episodes and reset_time_s > 0:
            echo(f"reset: {reset_time_s:g} s, move the leader to READY and reset the board"); drive(leader, follower, mapper, reset_time_s, fps, log, echo, **{k: v for k, v in kw.items() if k in ("clock", "sleep")})
    return saved


def lerobot_features(follower):
    """Dataset features exactly as lerobot-record builds them (default processors): action = the follower's action features, observation = its observation features."""
    from lerobot.utils.feature_utils import combine_feature_dicts, hw_to_dataset_features
    return combine_feature_dicts(hw_to_dataset_features(follower.action_features, "action", True), hw_to_dataset_features(follower.observation_features, "observation", True))


def lerobot_make_frame(dataset):
    from lerobot.utils.feature_utils import build_dataset_frame

    def make_frame(obs, action, task):
        return {**build_dataset_frame(dataset.features, obs, prefix="observation"), **build_dataset_frame(dataset.features, action, prefix="action"), "task": task}
    return make_frame


def cameras_config(overhead, wrist):
    from lerobot.cameras.opencv import OpenCVCameraConfig

    def one(src):
        src = int(src) if str(src).isdigit() else src
        return OpenCVCameraConfig(index_or_path=src, width=1280, height=720, fps=30, fourcc="MJPG")
    cams = {}
    if overhead is not None:
        cams["overhead"] = one(overhead)
    if wrist is not None:
        cams["wrist"] = one(wrist)
    return cams


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    T.add_common_args(ap)
    ap.add_argument("--dataset-repo-id", help="e.g. local/my_king_moves (required to record)")
    ap.add_argument("--dataset-root", help="default: $HF_LEROBOT_HOME/<repo id>")
    ap.add_argument("--task", help="the instruction stored with every frame, e.g. 'Move the king from e2 to b3' (required to record)")
    ap.add_argument("--num-episodes", type=int, default=1); ap.add_argument("--episode-time-s", type=float, default=20.0); ap.add_argument("--reset-time-s", type=float, default=0.0)
    ap.add_argument("--resume", action="store_true", help="append to an existing dataset")
    ap.add_argument("--overhead"); ap.add_argument("--wrist")
    ap.add_argument("--seconds", type=float, default=None, help="--dry-run only: stop after this many seconds")
    a = ap.parse_args(argv)
    mapper = T.resolve(a, ap)
    live = not a.dry_run and not a.check_only
    if live and not (a.dataset_repo_id and a.task):
        ap.error("recording needs --dataset-repo-id and --task")
    leader, follower = open_devices_for_record(a)
    if a.check_only:
        T.report_check(leader, follower, mapper)
        return
    log = T.ClipLog(Path(a.clip_log))
    if a.dry_run:
        try:
            res = T.run(leader, None, mapper, a.fps, a.seconds, log, dry_run=True)
        except KeyboardInterrupt:
            res = log.summary()
        finally:
            leader.disconnect()
        print("summary:", json.dumps(res), "(dry run: nothing was recorded)")
        return
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.utils.constants import HF_LEROBOT_HOME
    root = Path(a.dataset_root) if a.dataset_root else Path(HF_LEROBOT_HOME) / a.dataset_repo_id
    feats = lerobot_features(follower)
    try:
        if a.resume:
            dataset = LeRobotDataset.resume(a.dataset_repo_id, root=root, image_writer_threads=4 * max(1, len(follower.cameras)))
        else:
            dataset = LeRobotDataset.create(a.dataset_repo_id, a.fps, root=root, robot_type=follower.name, features=feats, use_videos=True, image_writer_threads=4 * max(1, len(follower.cameras)))

        make_frame = lerobot_make_frame(dataset)
        header = dict(follower_id=a.follower_id, leader_id=a.leader_id, note="action = the corrected command sent to the long follower (teleop_long offset + clips), not the raw leader reading")
        if a.ramp_start_s > 0:
            T.ramp_to_leader(leader, follower, mapper, a.ramp_start_s, a.fps)
        run_session(leader, follower, mapper, dataset, make_frame, a.task, a.num_episodes, a.fps, a.episode_time_s, a.reset_time_s, log, root, header)
    finally:
        try:
            dataset.finalize()
        except Exception:
            pass
        leader.disconnect(); follower.disconnect()
    print("summary:", json.dumps(log.summary()))


def open_devices_for_record(a):
    cams = cameras_config(a.overhead, a.wrist) if (not a.dry_run and not a.check_only and (a.overhead is not None or a.wrist is not None)) else None
    return T.open_devices(a, cams)


if __name__ == "__main__":
    main()
