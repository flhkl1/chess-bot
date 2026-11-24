"""Demo videos (before/after a simulator change): record ONE real executed move of the departure sweep as a replayable trace (.npz), against whichever worktree --root points to.
The scene is departure_sweep.build (long arm, 103.3 mm rail base, layout R board 0 stop 0, FIDE c02 pieces, 57 mm squares, wrist housing, DGT clock); the move is planned and executed by the
project's own Player + dynamic sim; nothing is keyframed. The trace ends where the move ends (success) or where the planner/sim gave up (failure); `result` is written next to it as JSON.
    python record_departure_trace.py --root WORKTREE --spec departure_cases_R.json --case sw_legal_3 --out OUT.trace.npz [--raise-mm 103.3] [--fen F --uci U --name N]
Render with ik_chess.record.render_trace (see scripts/demo_before_after.py)."""
import argparse, json, os, sys, time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--root", required=True); ap.add_argument("--spec", default=None); ap.add_argument("--case", default=None)
ap.add_argument("--fen", default=None); ap.add_argument("--uci", default=None); ap.add_argument("--out", required=True)
ap.add_argument("--raise-mm", type=float, default=103.3); ap.add_argument("--ghost-housing", action="store_true", help="wrist-camera demo BEFORE: the planner is blind to the camera box (IK_GHOST_HOUSING=1, no mass) but the box has contacts in the physics (IK_HOUSING_PHYSICS=1) so it really hits pieces");
ap.add_argument("--housing-physics", action="store_true", help="give the camera box contacts in the physics (IK_HOUSING_PHYSICS=1) without blinding the planner (the AFTER of the wrist-camera demo)");
ap.add_argument("--no-monitor", action="store_true", help="SIM ONLY: do not freeze/abort on the tracking monitor; log when it would have fired"); ap.add_argument("--every", type=int, default=4)
a = ap.parse_args()
ROOT = Path(a.root).resolve()
if a.ghost_housing:
    os.environ["IK_GHOST_HOUSING"] = "1"; os.environ["IK_HOUSING_PHYSICS"] = "1"
if a.housing_physics:
    os.environ["IK_HOUSING_PHYSICS"] = "1"
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "src")]
os.environ.setdefault("MUJOCO_GL", "egl")
import chess

from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.record import Trace
from ik_chess.world import SimWorld
from real.wrist_housing import housing_geoms

if a.case:
    sp = next(s for s in json.loads(Path(a.spec).read_text()) if s["name"] == a.case)
    fen, uci = sp["fen"], sp["uci"]
else:
    fen, uci = a.fen, a.uci
b = chess.Board(fen)
san = b.san(chess.Move.from_uci(uci))
setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
wg = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
L = layout_for(0.057, "long", border=0.025, robot_white=b.turn, piece_set="fide_c02")
sx, sy = 0.3852, 0.160
L = L.with_(center=(0.3852, 0.488), yaw_deg=(180.0 if b.turn else 0.0), robots=((sx, sy - 0.0388, 0.0),), arm_raise=a.raise_mm * 1e-3, board_thick=0.020, wrist_geoms=wg, tray_gap=0.6,
            clock_center=(0.6632, 0.3275), clock_yaw_deg=90.0, clock_size=(0.155, 0.060, 0.0833), button_dx=0.0455, button_protrude=0.005)
if a.ghost_housing:
    L = L.with_(wrist_mass=())
w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
w.reset_arms()
mo = Skills(w, 0, log=None)
pl = Player(w, mo, "oracle")
pl.reset(b)
tr = Trace(w, every=a.every)
tr.attach_skills([mo])
tr.caption = f"Move {san}"
nm = None
if a.no_monitor:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import nomonitor
    nm = nomonitor.install(mo.srv, tr)
t0 = time.time()
try:
    r = pl.play(b, chess.Move.from_uci(uci))
    res = dict(ok=bool(r.ok), phase=r.phase, why=str(r.why)[:300], knocked=str(getattr(r, "knocked", "")), nontarget_disp_mm=round(float(getattr(r, "nontarget_max_disp_mm", 0.0)), 1), max_tilt=round(float(getattr(r, "max_tilt", 0.0)), 1))
except Exception as e:      # noqa: BLE001
    res = dict(ok=False, phase="exception", why=repr(e)[:300])
res.update(**(nm or {}), no_monitor=bool(a.no_monitor), san=san, uci=uci, fen=fen, raise_mm=a.raise_mm, frames=tr.frames(), wall_s=round(time.time() - t0), root=str(ROOT))
tr.hold(40)
tr.save(a.out)
Path(a.out + ".json").write_text(json.dumps(res, indent=1))
print(json.dumps(res))
