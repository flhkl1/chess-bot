"""Integration test (skipped unless IKTEACH_IK_ROOT and IKTEACH_PREFIX are set): export 8 short episodes of a game trace and assert that
the RSS of the main process and of the render worker stops growing: growth from episode 3 to episode 8 under 50 MB each.
It needs a GPU/EGL (or osmesa) and the ik_chess checkout, so run it as a dibs job:

  IKTEACH_IK_ROOT=<ik-chess>/ik_chess IKTEACH_PREFIX=<game prefix> MUJOCO_GL=egl python -m pytest -q tests/test_ikteach_export_memory.py
"""
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

IK, PFX = os.environ.get("IKTEACH_IK_ROOT"), os.environ.get("IKTEACH_PREFIX")
pytestmark = pytest.mark.skipif(not (IK and PFX), reason="needs IKTEACH_IK_ROOT and IKTEACH_PREFIX (see the module docstring)")


def test_rss_is_flat_after_the_third_episode():
    script = Path(__file__).resolve().parents[1] / "src" / "ikteach" / "export_lerobot.py"
    with tempfile.TemporaryDirectory(dir=os.environ.get("IKTEACH_TMP", None)) as td:
        out = subprocess.run([sys.executable, str(script), "--ik-root", IK, "--prefix", PFX, "--out", f"{td}/ds", "--plies", *map(str, range(1, 9)),
                              "--workers", "1", "--part-size", "100"], capture_output=True, text=True, timeout=1800)
    rows = [tuple(map(float, m.groups())) for m in re.finditer(r"MEM episode (\d+) main_rss_mb (\d+) worker_pid \d+ worker_rss_mb (\d+) live_renderers (\d+)", out.stdout)]
    assert len(rows) == 8, out.stdout[-2000:] + out.stderr[-2000:]
    by_ep = {int(r[0]): r for r in rows}
    assert by_ep[8][1] - by_ep[3][1] < 50, f"main RSS grew {by_ep[8][1] - by_ep[3][1]:.0f} MB from episode 3 to 8"
    assert by_ep[8][2] - by_ep[3][2] < 50, f"worker RSS grew {by_ep[8][2] - by_ep[3][2]:.0f} MB from episode 3 to 8"
    assert max(r[3] for r in rows) <= 1, "more than one live Renderer in the worker"
