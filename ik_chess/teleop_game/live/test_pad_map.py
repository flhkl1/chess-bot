"""Runs the node test of the gamepad mapping (pad_map.js, simulated Gamepad states, no browser, no arm). #535"""
import shutil
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent


@pytest.mark.skipif(shutil.which("node") is None, reason="needs node")
def test_pad_map_node():
    r = subprocess.run(["node", str(HERE / "test_pad_map.mjs")], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "all checks passed" in r.stdout
