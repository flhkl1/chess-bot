"""/tmp is tmpfs (RAM): building the arm models and rendering a 2-chunk clip must not leave anything behind in the temp dir
(the compiled-model dirs of arm.TorqueModel and the chunk parts of record.render_trace used to leak 36 MB each).
Run from ik_chess/: python -m pytest tests/test_tmp_leak.py -q"""
import os
import sys
import tempfile
from pathlib import Path

import chess

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.record import Trace, render_trace  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _entries():
    return {e for e in os.listdir(tempfile.gettempdir()) if e != "ik_chess_meshes"}      # the mesh cache is one shared, bounded dir


def test_no_temp_leak(tmp_path):
    before = _entries()
    L = layout_for(0.040, "extended", two_robots=True)
    w = SimWorld(L, seed=1, arm="extended")
    w.setup(chess.Board())
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]          # builds a TorqueModel per robot
    tr = Trace(w, every=4)
    tr.attach_skills(mos)
    for _ in range(6):
        w.srv.wait(0.1)
    tr.hold(6)
    npz = str(tmp_path / "t.npz")
    tr.save(npz)
    render_trace(npz, str(tmp_path / "t.mp4"), size=(320, 180), workers=2, hq=False)
    assert (tmp_path / "t.mp4").exists()
    leaked = _entries() - before
    assert not leaked, f"leaked into {tempfile.gettempdir()}: {sorted(leaked)}"
