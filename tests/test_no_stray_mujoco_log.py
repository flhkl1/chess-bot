"""MuJoCo writes MUJOCO_LOG.TXT into the current directory when a model loads. A stray copy was committed once (src/robot/analysis/structural/) and kept tripping agents (it shows up as an untracked or
modified file in every worktree). No MUJOCO_LOG.TXT may be tracked, and the root .gitignore must ignore it. Pure git, no simulation."""
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_no_mujoco_log_is_tracked():
    out = subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.splitlines()
    stray = [p for p in out if Path(p).name.upper() == "MUJOCO_LOG.TXT"]
    assert stray == [], f"a MuJoCo log is tracked in git, remove it with `git rm --cached`: {stray}"


def test_the_root_gitignore_ignores_it():
    # read the staged/committed copy, not the working tree: the local CI's sparse checkout has no root .gitignore file (the file is still in the index)
    text = subprocess.run(["git", "show", ":.gitignore"], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    assert "MUJOCO_LOG.TXT" in [ln.strip() for ln in text.splitlines()]
