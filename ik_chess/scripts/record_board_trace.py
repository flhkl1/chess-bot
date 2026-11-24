"""Demo videos (#239/#253 board contact): record ONE pick + carry + place + home of a pawn (polyhaven_staunton, long arm, seed 5: the test_board_penetration scenario) against the worktree --root,
as a replayable trace, and measure the pawn's peak press depth into the board while held and at rest after release (same measure as tests/test_board_penetration.py).
    python record_board_trace.py --root WORKTREE --out OUT.trace.npz [--type pawn]"""
import argparse, json, os, sys, time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--root", required=True); ap.add_argument("--out", required=True); ap.add_argument("--type", default="pawn"); ap.add_argument("--every", type=int, default=4)
a = ap.parse_args()
ROOT = Path(a.root).resolve()
os.environ.setdefault("MUJOCO_GL", "egl")
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "src")]
from ik_chess.motion import Skills
from ik_chess.record import Trace
from simtest import band
from simtest.trace import lowest_z

w = band.build_world("polyhaven_staunton", "long", 5)
L = w.L
name = min([n for n in w.names if n.startswith("w_" + band.TYPES[a.type] + "_")], key=lambda n: abs("abcdefgh".index(w.meta["piece_start"][n][0]) - 3.5))
w.reset_arms()
mo = Skills(w, 0)
tr = Trace(w, every=a.every)
tr.attach_skills([mo])
tr.caption = f"{name}: pick, carry, place"
peak = [0.0]


def hook(srv):
    if mo.held == name:
        peak[0] = max(peak[0], L.board_top - lowest_z(w, name))


w.clock.hooks.append(hook)
t0 = time.time()
mo.pick(name, w.pos(name)[:2])
mo.place(L.square_xy("c4"))
mo.go_home()
rest = L.board_top - lowest_z(w, name)
res = dict(piece=name, peak_held_mm=round(1000 * peak[0], 2), rest_mm=round(1000 * rest, 2), frames=tr.frames(), wall_s=round(time.time() - t0), root=str(ROOT), ok=True, san="pawn move")
tr.hold(40)
tr.save(a.out)
Path(a.out + ".json").write_text(json.dumps(res, indent=1))
print(json.dumps(res))
