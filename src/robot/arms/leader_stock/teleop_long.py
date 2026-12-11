#!/usr/bin/env python3
"""Teleoperation of the LONG SO-101 follower from a STOCK so_leader (issue #75, docs/LEADER_STOCK.md).

Why this exists: LeRobot copies the leader's calibrated degrees to the follower, deg = (raw - (range_min + range_max)/2) * 360/4095. The long follower's
shoulder_lift range is cut by the spring post, so its midpoint differs from the leader's by ~21-23 deg and EVERY lift command would be that far off. Lowering the
follower's range_min would remove the stop (write_calibration writes range_min/max into the servo's Min/Max_Position_Limit). So the follower's calibration stays
as recorded (range_min AT the post) and this wrapper, between `leader.get_action()` and `follower.send_action()`, does what stock `lerobot-teleoperate` does not:

  1. adds the per-joint offset (mid_leader - mid_follower) ticks, in degrees (+ optional manual trims), so the same physical pose reads the same;
  2. clips shoulder_lift to [-55, +75] deg (model frame: 0 = the middle pose both arms were homed in; the post is at -60 deg) and every other joint to the follower's
     calibrated [range_min, range_max];
  3. logs every clip (a JSONL file, one line per frame that clips; a console line when a joint starts/stops clipping) and prints a summary at exit;
  4. never writes the follower's calibration: range_min stays at the post.

  python teleop_long.py --leader-port /dev/ttyACM0 --leader-id my_leader --follower-port /dev/ttyACM1 --follower-id long_follower --dry-run
      reads the leader, prints the commands, and does NOT connect to the follower (safe: nothing can move).
  python teleop_long.py ... --check-only --i-am-at-the-robot   read-only start check at the READY pose: prints follower - command per joint and the suggested --trim
  python teleop_long.py ... --i-am-at-the-robot          live: only with the person at the robot, E-stop in reach (agents must never run this).

Calibration files default to LeRobot's: $HF_LEROBOT_CALIBRATION/{teleoperators/so_leader,robots/so_follower}/<id>.json (or pass --leader-calib / --follower-calib).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

MOTORS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM = MOTORS[:5]
MAX_RES = 4095              # LeRobot DEGREES normalisation: model_resolution - 1
TICKS = 4096                # physical STS3215 encoder resolution (ticks per turn)
DEFAULT_FOLLOWER_ID = "so101_long_follower"   # the long follower's LeRobot id and calibration file name (calib/lerobot/robots/so_follower/<id>.json); anything containing "long" counts as long
DEFAULT_LEADER_ID = "leader"
LIFT_MODEL_LIMITS_DEG = (-55.0, 75.0)    # was -58 (spring post at -60 deg, VERIFICATION.md). -55 since #151: the steel-pin anchor stack (bolt head, washer, nut) leaves 7 mm at -55 and touches the upper-arm plates at -60, so the lower limit moves up; +75 since #300: the gripper first touches the shoulder bracket's spring-pin hardware at lift 90 / elbow +95 (27 mm clear at 75; normal use stays under 60)
START_TOL_DEG = 20.0        # live mode refuses to start if the follower is farther than this from its first command


def _mid(c):
    return 0.5 * (c["range_min"] + c["range_max"])


@dataclass
class ClipEvent:
    t: float
    joint: str
    requested_deg: float      # what the (offset-corrected) leader asked of the follower, follower degrees
    sent_deg: float
    reason: str


@dataclass
class LongFollowerMap:
    """Pure function of the two calibrations (dicts as in LeRobot's calibration JSON: {motor: {range_min, range_max, ...}}). No hardware here."""
    leader_cal: dict
    follower_cal: dict
    trim_deg: dict = field(default_factory=dict)
    lift_model_limits_deg: tuple = LIFT_MODEL_LIMITS_DEG

    def __post_init__(self):
        for who, cal in (("leader", self.leader_cal), ("follower", self.follower_cal)):
            for m in MOTORS:
                if m not in cal:
                    raise KeyError(f"{who} calibration has no '{m}'")
        self.offset_deg = {m: (_mid(self.leader_cal[m]) - _mid(self.follower_cal[m])) * 360.0 / MAX_RES + float(self.trim_deg.get(m, 0.0)) for m in ARM}
        self.bounds_raw = {m: (float(self.follower_cal[m]["range_min"]), float(self.follower_cal[m]["range_max"])) for m in ARM}
        lo_post = 2048.0 + self.lift_model_limits_deg[0] * TICKS / 360.0      # raw tick of the -55 deg soft limit (homing puts the middle pose at raw 2048)
        hi_post = 2048.0 + self.lift_model_limits_deg[1] * TICKS / 360.0
        lo, hi = self.bounds_raw["shoulder_lift"]
        self.bounds_raw["shoulder_lift"] = (max(lo, lo_post), min(hi, hi_post))
        self._why = {m: ("follower range_min", "follower range_max") for m in ARM}
        self._why["shoulder_lift"] = (f"lift soft limit {self.lift_model_limits_deg[0]:g} deg" if lo_post >= lo else "follower range_min (the post)",
                                      f"lift limit {self.lift_model_limits_deg[1]:g} deg" if hi_post <= hi else "follower range_max")

    def deg_bounds(self, m):
        """Follower-degree bounds of a joint (what the clip enforces)."""
        mid = _mid(self.follower_cal[m])
        lo, hi = self.bounds_raw[m]
        return (lo - mid) * 360.0 / MAX_RES, (hi - mid) * 360.0 / MAX_RES

    def map(self, action: dict, t: float = 0.0):
        """leader action {'<motor>.pos': value} (LeRobot calibrated degrees; gripper 0-100) -> (follower action, [ClipEvent])."""
        out, events = {}, []
        for m in ARM:
            want = float(action[f"{m}.pos"]) + self.offset_deg[m]
            lo, hi = self.deg_bounds(m)
            if want < lo:
                events.append(ClipEvent(t, m, want, lo, self._why[m][0])); want = lo
            elif want > hi:
                events.append(ClipEvent(t, m, want, hi, self._why[m][1])); want = hi
            out[f"{m}.pos"] = want
        g = float(action["gripper.pos"])
        gc = min(100.0, max(0.0, g))
        if gc != g:
            events.append(ClipEvent(t, "gripper", g, gc, "gripper range 0-100"))
        out["gripper.pos"] = gc
        return out, events


class ClipLog:
    """JSONL log of every frame that clips + a console line when a joint starts or stops clipping + a summary."""

    def __init__(self, path: Path | None, echo=print):
        self.f = open(path, "a") if path else None
        self.active, self.frames, self.echo = set(), {}, echo

    def update(self, events, t):
        now = {e.joint for e in events}
        for e in events:
            self.frames[e.joint] = self.frames.get(e.joint, 0) + 1
            if self.f:
                self.f.write(json.dumps(dict(t=round(e.t, 4), joint=e.joint, requested_deg=round(e.requested_deg, 3), sent_deg=round(e.sent_deg, 3), reason=e.reason)) + "\n")
            if e.joint not in self.active:
                self.echo(f"[clip] t={t:7.2f}s {e.joint}: the long arm stays at its limit {e.sent_deg:+.1f} deg ({e.reason}); the small arm asks {e.requested_deg:+.1f}. "
                          f"Normal at the folded ready pose: it follows again once the small arm moves inside the limit (still running)")
        for j in self.active - now:
            self.echo(f"[clip] t={t:7.2f}s {j}: back inside the limit, following again")
        self.active = now
        if self.f:
            self.f.flush()

    def summary(self):
        return dict(frames_clipped_per_joint=dict(self.frames))


def load_cal(path):
    d = json.loads(Path(path).read_text())
    return {k: v for k, v in d.items() if not k.startswith("_")}


def start_check(leader, follower, mapper: LongFollowerMap):
    """Read-only: follower present position minus the command the wrapper would send for the leader's present pose, per arm joint (deg). With both arms hand-posed
    in the SAME physical pose (e.g. READY) this is the residual calibration error; the suggested trim is follower - command. Sends nothing."""
    cmd, _ = mapper.map(leader.get_action())
    obs = follower.get_observation()
    dev = {m: float(obs[f"{m}.pos"]) - cmd[f"{m}.pos"] for m in ARM}
    return dict(deviation_deg=dev, suggested_trim=dict(dev))


def ramp_to_leader(leader, follower, mapper: LongFollowerMap, seconds, fps=30.0, echo=print, clock=time.perf_counter, sleep=time.sleep):
    """Opt-in slow start (--ramp-start-s): move the follower from wherever it is to the leader's current (offset, clipped) command, linearly over
    `seconds`, the target re-read every tick (hold the leader still). For a ready pose outside the clip range: the long arm's folded rest sits on the
    spring post at lift -63 deg, below the -17 deg floor, so the first command would otherwise be a 46 deg jump (refused by the start check).
    Ends where the start check passes. Ctrl-C stops it; the follower then holds where it is. Returns the last command sent."""
    obs = follower.get_observation()
    start = {f"{m}.pos": float(obs[f"{m}.pos"]) for m in MOTORS}
    n = max(1, int(round(seconds * fps)))
    echo(f"slow start: the follower moves to the leader's pose over {seconds:g} s; hold the leader still (Ctrl-C stops, the arm holds where it is)")
    cmd, t0 = None, clock()
    for k in range(1, n + 1):
        target, _ = mapper.map(leader.get_action(), clock() - t0)
        cmd = {key: start[key] + (k / n) * (target[key] - start[key]) for key in target}
        follower.send_action(cmd)
        sleep(max(0.0, t0 + k / fps - clock()))
    echo("slow start done. MOVE THE SMALL (LEADER) ARM BY HAND NOW: the long arm copies it. Its shoulder starts to follow once the small arm's upper arm is about upright")
    return cmd


def run(leader, follower, mapper: LongFollowerMap, fps=30.0, seconds=None, log: ClipLog | None = None, dry_run=True, echo=print, clock=time.perf_counter, sleep=time.sleep):
    """The teleop loop. `leader.get_action()` -> mapper -> `follower.send_action()` (skipped in dry-run). leader/follower are duck-typed so a mocked bus can stand in.
    Live mode first checks that the follower is within START_TOL_DEG of the first command and raises otherwise (move the leader to match, or the follower would jump)."""
    log = log or ClipLog(None, echo)
    t0, n, first = clock(), 0, True
    timing = LoopTiming(fps)
    try:
        while seconds is None or clock() - t0 < seconds:
            t = clock() - t0
            _step(leader, follower, mapper, log, t, first, dry_run, echo)
            first = False
            n += 1
            timing.add(clock() - t0 - t)
            sleep(max(0.0, 1.0 / fps - (clock() - t0 - t)))
    finally:
        timing.total_s = clock() - t0
        timing.frames = n
        echo("loop timing: " + json.dumps(timing.summary()))
    return dict(frames=n, timing=timing.summary(), **log.summary())


class LoopTiming:
    """Per-frame work time (leader read + map + follower write) and the achieved loop rate, so a jerky session can be told apart from a slow bus."""

    def __init__(self, fps):
        self.fps, self.work, self.total_s, self.frames = fps, [], 0.0, 0

    def add(self, work_s):
        self.work.append(work_s)

    def summary(self):
        w = sorted(self.work)
        if not w:
            return dict(frames=0)
        pct = lambda q: round(1000.0 * w[min(len(w) - 1, int(q * len(w)))], 2)        # noqa: E731
        return dict(target_hz=self.fps, achieved_hz=round(self.frames / self.total_s, 1) if self.total_s else None, work_ms_p50=pct(0.5), work_ms_p95=pct(0.95),
                    work_ms_max=round(1000.0 * w[-1], 2), overruns=sum(1 for x in w if x > 1.0 / self.fps))


def _step(leader, follower, mapper, log, t, first, dry_run, echo):
    """One teleop frame: leader -> mapper -> follower (or print in dry-run)."""
    cmd, events = mapper.map(leader.get_action(), t)
    if first and not dry_run:
        dev = start_check(leader, follower, mapper)["deviation_deg"]
        far = {m: round(v, 1) for m, v in dev.items() if abs(v) > START_TOL_DEG}
        if far:
            raise RuntimeError(f"refusing to start: follower is far from the leader's first command (follower - command, deg): {far}. Put both arms in the same pose (e.g. READY) and retry.")
    log.update(events, t)
    if dry_run:
        echo("t=%6.2f  " % t + "  ".join(f"{m[:8]} {cmd[f'{m}.pos']:+7.2f}" for m in MOTORS) + (f"   [CLIP {','.join(e.joint for e in events)}]" if events else ""))
    else:
        follower.send_action(cmd)


def is_long_id(follower_id: str) -> bool:
    return "long" in follower_id.lower()


def add_common_args(ap):
    """Arguments shared by teleop_long.py and record_long.py."""
    ap.add_argument("--leader-port", required=True); ap.add_argument("--leader-id", default=DEFAULT_LEADER_ID)
    ap.add_argument("--follower-port"); ap.add_argument("--follower-id", default=DEFAULT_FOLLOWER_ID, help=f"default {DEFAULT_FOLLOWER_ID}; must contain 'long' (this wrapper is for the long arm only)")
    ap.add_argument("--leader-calib"); ap.add_argument("--follower-calib")
    ap.add_argument("--dry-run", action="store_true", help="read the leader and print the follower commands; the follower is NOT connected, nothing is sent or recorded")
    ap.add_argument("--i-am-at-the-robot", action="store_true", help="required for live mode: a person is at the robot with the E-stop in reach")
    ap.add_argument("--check-only", action="store_true", help="live connection, READ-ONLY: print follower - command per joint (arms hand-posed in the same pose) and the suggested --trim, send nothing")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--max-relative-target", type=float, default=8.0, help="LeRobot per-tick cap on the follower's goal step (deg); live mode only")
    ap.add_argument("--ramp-start-s", type=float, default=0.0, help="live mode: first move the follower slowly (this many s) from where it is to the leader's pose, e.g. from the long arm's folded rest below the lift floor; 0 = off (refuse when far)")
    ap.add_argument("--trim", action="append", default=[], metavar="JOINT=DEG", help="manual trim added to the offset, e.g. shoulder_lift=-0.5 (from the READY-pose check)")
    ap.add_argument("--lift-limits", type=float, nargs=2, default=list(LIFT_MODEL_LIMITS_DEG), metavar=("MIN", "MAX"))
    ap.add_argument("--clip-log", default="teleop_long_clips.jsonl")
    ap.add_argument("--allow-any-id", action="store_true", help=argparse.SUPPRESS)


def resolve(a, ap):
    """Stage and id checks, calibration files -> LongFollowerMap. Exits with a message on any problem."""
    if a.check_only:
        a.dry_run = False
    if not is_long_id(a.follower_id) and not a.allow_any_id:
        ap.error(f"--follower-id {a.follower_id!r} does not contain 'long': this wrapper is for the LONG follower only (clips shoulder_lift at -55 deg and adds the long arm's offset). "
                 f"For a stock follower use plain lerobot-teleoperate / lerobot-record. The long follower's id is {DEFAULT_FOLLOWER_ID}.")
    if not a.dry_run and not a.i_am_at_the_robot:
        ap.error("live mode needs --i-am-at-the-robot (a person at the robot); use --dry-run to only read the leader")
    if not a.dry_run and not a.follower_port:
        ap.error("--follower-port is required in live mode")
    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, ROBOTS, TELEOPERATORS
    lp = Path(a.leader_calib) if a.leader_calib else HF_LEROBOT_CALIBRATION / TELEOPERATORS / "so_leader" / f"{a.leader_id}.json"
    fp = Path(a.follower_calib) if a.follower_calib else HF_LEROBOT_CALIBRATION / ROBOTS / "so_follower" / f"{a.follower_id}.json"
    for p in (lp, fp):
        if not p.is_file():
            sys.exit(f"calibration file not found: {p} (calibrate that arm first, see docs/LEADER_STOCK.md)")
    trims = {k: float(v) for k, v in (t.split("=") for t in a.trim)}
    mapper = LongFollowerMap(load_cal(lp), load_cal(fp), trims, tuple(a.lift_limits))
    print("offsets (follower deg = leader deg + offset):", {m: round(v, 3) for m, v in mapper.offset_deg.items()})
    print("follower bounds (deg):", {m: tuple(round(x, 1) for x in mapper.deg_bounds(m)) for m in ARM})
    return mapper


class SafeConnectError(RuntimeError):
    """The follower could not be connected without dropping or half-releasing the arm; the message says what to do."""


def safe_connect(follower, echo=print, sleep=time.sleep, retries=3):
    """Connect the LONG follower WITHOUT dropping it (#143, the team's finding of 2026-11-21: ik_chess/real/driver.py LeRobotDriver.connect on nov21).
    LeRobot's connect() runs configure(), which turns the torque OFF on every servo while it rewrites their settings ("we assume the arm is at rest"): an arm holding a pose away
    from rest FALLS, and the falling motors' noise can garble a servo's reply so the torque is only partly restored. So:
      1. open the bus (no calibration, no writes), refuse a follower whose servo limits do not match its calibration file;
      2. read Torque_Enable and Present_Position, and set Goal_Position = Present_Position on every servo BEFORE any torque comes on (no jump);
      3. if ANY servo already has torque on, KEEP it on and skip configure() (the settings live in the servos' EEPROM; a changed P/I/D or lead cap is applied only by a limp-arm connect);
         turn the torque on where it is off, retry, then READ IT BACK: a servo whose torque-enable did not take stops the run with a clear message (a half-limp arm is not driven);
      4. if the arm is fully limp, configure() is harmless: retry its lost packets, set the goals again, and read the torque back the same way.
    The follower must be built with disable_torque_on_disconnect=False (open_devices does that) so that leaving does not drop the arm either."""
    bus = follower.bus
    bus.connect()
    if not follower.is_calibrated:
        bus.disconnect(disable_torque=False)
        raise SafeConnectError("the follower's servo limits do not match its calibration file: stop, recalibrate (docs/LEADER_STOCK.md), do not continue")
    for cam in getattr(follower, "cameras", {}).values():
        cam.connect()

    def hold():
        bus.sync_write("Goal_Position", dict(bus.sync_read("Present_Position", normalize=False, num_retry=retries)), normalize=False, num_retry=retries)

    def verify(stage):
        left = [m for m, v in bus.sync_read("Torque_Enable", normalize=False, num_retry=retries).items() if not int(v)]
        if left:
            raise SafeConnectError(f"{stage}: the torque-enable of {left} did not take (read back OFF). The arm may be partly limp: SUPPORT IT BY HAND, power-cycle the servo supply, and retry with the arm resting on its stops. Nothing was driven.")

    on = {m: int(v) for m, v in bus.sync_read("Torque_Enable", normalize=False, num_retry=retries).items()}
    hold()
    if any(on.values()):
        off = [m for m, v in on.items() if not v]
        if off:
            echo(f"torque was already ON on {[m for m, v in on.items() if v]}: kept; switching it on for {off} (goal = present, no jump)")
            bus.enable_torque(off, num_retry=retries)
        else:
            echo("torque already ON on every servo: kept, configure() skipped (the arm holds its pose)")
        verify("after torque-enable")
        return
    echo("arm is limp: running LeRobot's configure() (torque off/on is harmless now)")
    for attempt in range(retries):
        try:
            follower.configure()
            break
        except ConnectionError:
            if attempt == retries - 1:
                raise
            sleep(0.2)
    hold()
    verify("after configure()")


def open_devices(a, cameras=None):
    """Connect the leader (always) and the follower (not in --dry-run), never calibrating: that would rewrite range_min/max. -> (leader, follower or None)."""
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
    leader = SO101Leader(SO101LeaderConfig(port=a.leader_port, id=a.leader_id, use_degrees=True))
    leader.connect(calibrate=False)
    if not leader.is_calibrated:
        sys.exit("the leader's motor registers do not match its calibration file: recalibrate the leader first (lerobot calibration), then retry")
    follower = None
    if not a.dry_run:
        from lerobot.robots.so_follower import SO101Follower, SOFollowerRobotConfig
        follower = SO101Follower(SOFollowerRobotConfig(port=a.follower_port, id=a.follower_id, use_degrees=True, max_relative_target=a.max_relative_target, cameras=cameras or {},
                                                       disable_torque_on_disconnect=False))     # the default True would DROP the arm on every exit (#143)
        try:
            safe_connect(follower)
        except SafeConnectError as e:
            leader.disconnect(); follower.bus.disconnect(disable_torque=False)
            sys.exit(str(e))
    return leader, follower


def report_check(leader, follower, mapper):
    try:
        r = start_check(leader, follower, mapper)
    finally:
        leader.disconnect(); follower.disconnect()
    print("follower - command (deg), same physical pose on both arms:", {m: round(v, 2) for m, v in r["deviation_deg"].items()})
    print("suggested:", " ".join(f"--trim {m}={v:+.2f}" for m, v in r["suggested_trim"].items() if abs(v) >= 0.3) or "nothing to trim (all within 0.3 deg)")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--seconds", type=float)
    a = ap.parse_args(argv)
    mapper = resolve(a, ap)
    leader, follower = open_devices(a)
    if a.check_only:
        report_check(leader, follower, mapper)
        return
    log = ClipLog(Path(a.clip_log))
    try:
        if not a.dry_run and a.ramp_start_s > 0:
            ramp_to_leader(leader, follower, mapper, a.ramp_start_s, a.fps)
        res = run(leader, follower, mapper, a.fps, a.seconds, log, dry_run=a.dry_run)
    except KeyboardInterrupt:
        res = dict(frames_clipped_per_joint=log.summary()["frames_clipped_per_joint"])
    finally:
        leader.disconnect()
        if follower is not None:
            follower.disconnect()
    print("summary:", json.dumps(res))


if __name__ == "__main__":
    main()
