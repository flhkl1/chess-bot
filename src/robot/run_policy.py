"""Type a command, the arm moves the king: "Move the king to b3".

  python src/robot/run_policy.py --robot sim                      # Kripner's simulator (needs a GPU >= 16 GB,
                                                                  #   or --offload; or --policy stub to test)
  python src/robot/run_policy.py --robot real --port /dev/ttyACM0 --overhead 0 --wrist 2

The loop is Kripner's deployment loop (chess/sim/eval_e2e.py) for one robot: 15 Hz ticks, 50-action
chunks of which 10 are executed, the next chunk planned right away with real-time chunking, stage
switching, and the move ends when the arm is back at READY in the 'home' stage (or after 60 s).
"""

import argparse
import math
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))]


from commands import CommandError, KingTracker, parse  # noqa: E402
from robots import ready_wire, state_from_wire  # noqa: E402
from scheduler import ChunkScheduler, HomeDetector  # noqa: E402

TIMEOUT_S = 60.0   # Kripner's TRIAL_TIMEOUT_S


def run_move(robot, runner, prompt, timeout_s=TIMEOUT_S, sim_delay=5, log=print):
    """One whole move from READY back to READY. -> ("done" | "timeout", seconds)."""
    hz = runner.control_hz
    dt = 1.0 / hz
    sched = ChunkScheduler(runner.nact)
    home = HomeDetector(state_from_wire(ready_wire())[:5], settle_ticks=max(1, int(round(0.5 * hz))))
    pool = ThreadPoolExecutor(1) if robot.realtime else None
    pending = None        # real: Future; sim: (arrival tick, result)
    ticks, t_next, stage_seen = 0, time.monotonic(), None

    def delay_ticks():
        if not robot.realtime:
            return sim_delay
        lat = runner.latency_s or 5 * dt
        return int(min(runner.nact, max(1, math.ceil(lat * hz))))

    try:
        while True:
            # 1. a plan that was in flight lands: splice it, skipping what ran meanwhile
            if pending is not None:
                ready = pending.done() if robot.realtime else ticks >= pending[0]
                if ready:
                    raw, acts, stage = pending.result() if robot.realtime else pending[1]
                    sched.finish_prefetch(raw, acts)
                    sched.set_stage(*stage)
                    pending = None
            # 2. nothing queued, nothing in flight (the start of a move): plan now
            if sched.needs_fresh_plan():
                images, state = robot.observe()
                raw, acts, stage = runner.plan(images, state, prompt, sched.stage_i, sched.wins)
                sched.take_fresh(raw, acts)
                sched.set_stage(*stage)
                t_next = time.monotonic()
            # 3. start the next plan from the current observation, continuing the queued actions
            if pending is None and sched.can_prefetch():
                images, state = robot.observe()
                d = delay_ticks()
                left = sched.start_prefetch()
                args = (images, state, prompt, sched.stage_i, sched.wins, left, d)
                pending = pool.submit(runner.plan, *args) if robot.realtime else (ticks + d, runner.plan(*args))
            # 4. one control tick
            a = sched.pop_action()
            if a is not None:
                robot.act(a)
            t_next += dt
            robot.tick(t_next)
            ticks += 1
            if sched.stage != stage_seen:
                stage_seen = sched.stage
                log(f"  {ticks * dt:5.1f}s  stage: {stage_seen}")
            if sched.is_last_stage and home.update(robot.state()[:5]):
                return "done", ticks * dt
            if ticks * dt >= timeout_s:
                return "timeout", ticks * dt
    finally:
        if pool is not None:
            pool.shutdown(wait=True)


def make_robot(a):
    if a.robot == "sim":
        from robots import SimRobot

        return SimRobot(king=a.king_at or "e2")
    from robots import RealRobot

    r = RealRobot(a.port, a.id, a.overhead, a.wrist, dry_run=a.dry_run)
    r.connect()
    return r


def make_runner(a):
    if a.policy == "stub":
        from policy_runner import StubRunner

        return StubRunner(plan_s=0.0 if a.robot == "sim" else 0.2)
    from policy_runner import Pi05Runner

    ckpt = Path(a.ckpt)
    if not (ckpt / "pretrained_model" / "model.safetensors").exists() and not (ckpt / "model.safetensors").exists():
        raise SystemExit(f"no checkpoint weights under {ckpt}: run  bash scripts/get_checkpoint.sh  (README)")
    print("loading the checkpoint (a minute or two) ...", flush=True)
    return Pi05Runner(ckpt, device=a.device, offload=a.offload)


def handle(text, robot, runner, tracker, a):
    """One command. Returns False to quit."""
    kind, src, dst = parse(text)
    if kind == "quit":
        return False
    if kind == "where":
        print(f"the king is on {tracker.square}" if tracker.square else "I don't know where the king is")
        return True
    if kind == "set":
        tracker.square = dst
        if a.robot == "sim":
            robot.place_king(dst)
        print(f"ok, the king is on {dst}")
        return True
    prompt, src, dst = tracker.prompt_for((kind, src, dst))
    print(f"> {prompt}")
    robot.go_ready()
    end, secs = run_move(robot, runner, prompt)
    print(f"  {end} after {secs:.1f}s")
    if a.robot == "sim":
        landed = robot.king_square()
        ok = landed == dst and not robot.king_toppled()
        print(f"  the king is on {landed}{' (toppled)' if robot.king_toppled() else ''}: "
              f"{'success' if ok else 'missed'}")
        tracker.square = landed
    else:
        answer = input(f"  did the king end up on {dst}? [Y/n, or type the square it is on] ").strip().lower()
        if answer in ("", "y", "yes"):
            tracker.square = dst
        elif len(answer) == 2 and answer[0] in "abcdefgh" and answer[1] in "12345678":
            tracker.square = answer
        else:
            tracker.square = None
            print("  ok: put the king on a square and tell me, e.g. 'the king is on e4'")
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", choices=["sim", "real"], default="sim")
    ap.add_argument("--policy", choices=["pi05", "stub"], default="pi05",
                    help="stub: a stand-in that holds still (tests the loop without a checkpoint)")
    ap.add_argument("--ckpt", default=os.environ.get("CHESS_CKPT", str(ROOT / "checkpoints" / "pi05_king_reach_v1")))
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--offload", action="store_true", help="fit a small GPU (weights stream from RAM; slow)")
    ap.add_argument("--king-at", default=None, help="where the king starts, e.g. e2")
    ap.add_argument("--once", default=None, help="run one command and exit, e.g. 'Move the king to b3'")
    ap.add_argument("--port", default="/dev/ttyACM0", help="real: the follower's serial port (lerobot-find-port)")
    ap.add_argument("--id", default="follower", help="real: the follower's LeRobot calibration id")
    ap.add_argument("--overhead", default="0", help="real: overhead camera index or /dev/videoN")
    ap.add_argument("--wrist", default="2", help="real: wrist camera index or /dev/videoN")
    ap.add_argument("--dry-run", action="store_true", help="real: run everything but send no motor commands")
    a = ap.parse_args()

    tracker = KingTracker(ROOT / "data" / f"king_square_{a.robot}.json")
    if a.king_at:
        tracker.square = a.king_at
    robot = make_robot(a)
    if a.robot == "sim" and tracker.square:
        robot.place_king(tracker.square)
    runner = make_runner(a)
    try:
        if a.once:
            handle(a.once, robot, runner, tracker, a)
            return
        print("commands: 'Move the king to b3', 'the king is on e2', 'where', 'quit'")
        while True:
            try:
                if not handle(input("command> "), robot, runner, tracker, a):
                    break
            except CommandError as e:
                print(f"  {e}")
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        robot.go_rest()
        robot.close()


if __name__ == "__main__":
    main()
