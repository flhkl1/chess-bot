"""First sim demo: pick the black e7 pawn and place it on e5 (random piece offsets ON). python scripts/demo_pick_place.py out.mp4"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.motion import Fail, Skills  # noqa: E402
from ik_chess.record import Recorder  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

out = sys.argv[1] if len(sys.argv) > 1 else "pick_place.mp4"
w = SimWorld(seed=1, offset_frac=0.25)
q, *_ = w.kin.solve([0.0, 0.17, 0.15], 0.0, 20, np.array([0, 0.2, 0.6, 1.0, 0]))
w.srv.set_pose(np.append(q, 0.6))
mo = Skills(w)
rec = Recorder(w, out, cam="view2")
nm = w.truth_squares()["e7"]
before = w.snapshot()
mo.pick(nm, w.pos(nm)[:2])
mo.place(w.L.square_xy("e5"))
w.srv.wait(0.8)
rec.close()
err = np.linalg.norm(w.pos(nm)[:2] - w.L.square_xy("e5")) * 1000
print(f"placement error {err:.1f} mm; knocked: {w.knocked(before, {nm})}; sim time {w.srv.t:.1f} s")
