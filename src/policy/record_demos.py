"""Record your own king-move demonstrations by teleoperation (leader arm -> follower), one move per episode.

  python src/policy/record_demos.py --dataset local/my_king_moves --n 20 --king-at e2 \\
      --follower-port /dev/ttyACM0 --leader-port /dev/ttyACM1 --overhead 0 --wrist 2

Each episode is one `lerobot-record` call with its own instruction ("Move the king from e2 to b3"), the
same chain Kripner recorded: each move starts where the last one ended. Every episode must start and end
at READY (the pose in docs/ready_pose.jpg): move the leader there before you press Enter, do the move,
bring it back to READY and hold still until the episode times out. After each episode you grade it.
Then run src/policy/prepare_demos.py before training (it converts the joints to Kripner's units and adds
the stage marks the trainer needs).
"""

import argparse
import json
import os
import random
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [os.environ.get("VLA_CHESS", str(ROOT / "third_party" / "vla-chess"))]

GRADES = {"g": "good", "m": "mid", "b": "bad", "d": "drop"}


def dataset_root(repo_id):
    from lerobot.utils.constants import HF_LEROBOT_HOME

    return Path(HF_LEROBOT_HOME) / repo_id


def n_episodes(root):
    info = root / "meta" / "info.json"
    return json.loads(info.read_text())["total_episodes"] if info.exists() else 0


def cameras(overhead, wrist):
    def one(src):
        src = src if not str(src).isdigit() else int(src)
        return f"{{type: opencv, index_or_path: {src}, width: 1280, height: 720, fps: 30, fourcc: MJPG}}"

    return f"{{overhead: {one(overhead)}, wrist: {one(wrist)}}}"


def record_one(a, task, resume):
    cmd = ["lerobot-record",
           "--robot.type=so101_follower", f"--robot.port={a.follower_port}", f"--robot.id={a.follower_id}",
           f"--robot.cameras={cameras(a.overhead, a.wrist)}",
           "--teleop.type=so101_leader", f"--teleop.port={a.leader_port}", f"--teleop.id={a.leader_id}",
           f"--dataset.repo_id={a.dataset}", f"--dataset.single_task={task}", "--dataset.num_episodes=1",
           f"--dataset.episode_time_s={a.seconds}", "--dataset.reset_time_s=0", "--dataset.fps=30",
           "--dataset.push_to_hub=false", "--play_sounds=false", f"--resume={str(resume).lower()}"]
    print(" ".join(cmd[:3]) + " ...")
    subprocess.run(cmd, check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", default="local/my_king_moves")
    ap.add_argument("--n", type=int, default=10, help="episodes to record this session")
    ap.add_argument("--king-at", required=True, help="the square the king is on now")
    ap.add_argument("--seconds", type=float, default=20.0, help="episode length (Kripner's run 5-13 s)")
    ap.add_argument("--follower-port", default="/dev/ttyACM0")
    ap.add_argument("--leader-port", default="/dev/ttyACM1")
    ap.add_argument("--follower-id", default="follower")
    ap.add_argument("--leader-id", default="leader")
    ap.add_argument("--overhead", default="0")
    ap.add_argument("--wrist", default="2")
    ap.add_argument("--seed", type=int, default=None)
    a = ap.parse_args()

    from chess import task as T

    root = dataset_root(a.dataset)
    grades_path = root / "meta" / "chess_bot_grades.json"
    rng = random.Random(a.seed)
    squares = [f"{f}{r}" for f in "abcdefgh" for r in "12345678"]
    src = a.king_at
    for i in range(a.n):
        dst = rng.choice([s for s in squares if s != src])
        task = T.move_task(T.cell_from_name(src), T.cell_from_name(dst), "king")
        before = n_episodes(root)
        print(f"\n[{i + 1}/{a.n}] {task}")
        input("  Leader at READY, king on its square, hands clear. Press Enter to start recording.")
        record_one(a, task, resume=before > 0)
        after = n_episodes(root)
        if after == before:
            print("  nothing was saved; trying the same move again")
            continue
        g = ""
        while g not in GRADES:
            g = input("  grade: [g]ood, [m]id (on the square but sloppy), [b]ad (missed), [d]rop (unusable) ").strip()[:1]
        grades = json.loads(grades_path.read_text()) if grades_path.exists() else {}
        grades[str(before)] = GRADES[g]
        grades_path.write_text(json.dumps(grades, indent=1))
        if GRADES[g] in ("good", "mid"):
            src = dst
        else:
            src = input("  which square is the king on now? ").strip().lower() or src
    print(f"\n{n_episodes(root)} episodes in {root}. Next: python src/policy/prepare_demos.py {a.dataset}")


if __name__ == "__main__":
    main()
