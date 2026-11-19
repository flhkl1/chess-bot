"""setup/long_arm_guard.sh (sourced by setup/env.sh): lerobot-teleoperate / lerobot-record refuse the long follower and pass anything else through, in bash and zsh."""
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
GUARD = ROOT / "setup" / "long_arm_guard.sh"
SHELLS = [s for s in ("bash", "zsh") if shutil.which(s)]


@pytest.fixture
def fake_bin(tmp_path):
    d = tmp_path / "bin"; d.mkdir()
    for tool in ("lerobot-teleoperate", "lerobot-record"):
        f = d / tool
        f.write_text('#!/bin/sh\necho "PASSTHROUGH %s"\nfor a in "$@"; do echo "arg:$a"; done\n' % tool)
        f.chmod(0o755)
    return d


def run(shell, fake_bin, tool, *args, source=GUARD):
    script = f'. "{source}"; {tool} "$@"'
    return subprocess.run([shell, "-c", script, shell, *args], capture_output=True, text=True, env={"PATH": f"{fake_bin}:/usr/bin:/bin", "HOME": str(fake_bin)})


@pytest.mark.parametrize("shell", SHELLS)
@pytest.mark.parametrize("tool", ["lerobot-teleoperate", "lerobot-record"])
@pytest.mark.parametrize("robot_id", ["so101_long_follower", "my_LONG_arm", "Longfoo"])
def test_long_follower_is_refused_with_the_right_command(shell, tool, robot_id, fake_bin):
    r = run(shell, fake_bin, tool, "--robot.type=so101_follower", "--robot.port=/dev/ttyACM0", f"--robot.id={robot_id}", "--teleop.type=so101_leader",
            "--teleop.port=/dev/ttyACM1", "--teleop.id=leader", "--dataset.repo_id=local/x")
    assert r.returncode != 0 and "PASSTHROUGH" not in r.stdout
    assert "REFUSED" in r.stderr
    script = "teleop_long.py" if tool == "lerobot-teleoperate" else "record_long.py"
    assert f"src/robot/arms/leader_stock/{script}" in r.stderr
    assert "--dry-run" in r.stderr and "--check-only" in r.stderr and "--i-am-at-the-robot" in r.stderr
    assert "--follower-port /dev/ttyACM0" in r.stderr and "--leader-port /dev/ttyACM1" in r.stderr and f"--follower-id {robot_id}" in r.stderr
    if tool == "lerobot-record":
        assert "--dataset-repo-id local/x" in r.stderr


@pytest.mark.parametrize("shell", SHELLS)
def test_two_argument_form_is_refused_too(shell, fake_bin):
    r = run(shell, fake_bin, "lerobot-teleoperate", "--robot.id", "so101_long_follower", "--robot.port", "/dev/ttyACM9")
    assert r.returncode != 0 and "REFUSED" in r.stderr and "--follower-port /dev/ttyACM9" in r.stderr


@pytest.mark.parametrize("shell", SHELLS)
@pytest.mark.parametrize("tool", ["lerobot-teleoperate", "lerobot-record"])
def test_stock_follower_passes_through_unchanged(shell, tool, fake_bin):
    args = ["--robot.id=follower", "--robot.port=/dev/ttyACM0", "--dataset.single_task=Move the king long way round", "--dataset.repo_id=local/long_run"]
    r = run(shell, fake_bin, tool, *args)
    assert r.returncode == 0 and f"PASSTHROUGH {tool}" in r.stdout
    assert [l[4:] for l in r.stdout.splitlines() if l.startswith("arg:")] == args        # words with spaces and a "long" elsewhere are untouched
    r = run(shell, fake_bin, tool)                                                       # no arguments at all
    assert r.returncode == 0 and "PASSTHROUGH" in r.stdout


@pytest.mark.parametrize("shell", SHELLS)
def test_env_sh_wires_the_guard(shell, fake_bin, tmp_path):
    """sourcing setup/env.sh (no .venv needed) defines the guarded functions."""
    r = subprocess.run([shell, "-c", f'. "{ROOT}/setup/env.sh" >/dev/null 2>&1; lerobot-teleoperate --robot.id=so101_long_follower'], capture_output=True, text=True,
                       env={"PATH": f"{fake_bin}:/usr/bin:/bin", "HOME": str(tmp_path)}, cwd=ROOT)
    assert r.returncode != 0 and "REFUSED" in r.stderr
