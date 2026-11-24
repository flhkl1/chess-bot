"""Entry point: python ik_chess/real/run.py <command> ... (see real.cli).

  --old   run the code from before the merge with the newer simulator (nov21 at 7b7384e7, the code that ran the arm
          all afternoon on 2026-11-21), checked out in its own worktree ../chess-bot-ik-old (branch nov21-old, with its
          own calib/ as it was then). Same arguments otherwise; logs still land in ./runs. Without --old: the merged code.
"""
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

if __name__ == "__main__" and "--old" in sys.argv[1:]:
    old = Path(os.environ.get("IK_OLD_TREE", ROOT.parent / "chess-bot-ik-old"))
    entry = old / "ik_chess" / "real" / "run.py"
    if not entry.exists():
        sys.exit(f"--old: no pre-merge checkout at {old} (git worktree add ../chess-bot-ik-old nov21-old)")
    print(f"--old: running the pre-merge code ({old}, branch nov21-old)", flush=True)
    os.execv(sys.executable, [sys.executable, str(entry)] + [a for a in sys.argv[1:] if a != "--old"])

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.cli import main  # noqa: E402

if __name__ == "__main__":
    main()
