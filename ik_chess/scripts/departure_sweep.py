"""#141 / simul-rail: run first moves of real games from home on the LONG arm at a given base height through the dynamic sim (servo model, tracking monitor, torque limits), one process per case.
Build = the simul-rail layout R, board 0, stop 0 (docs/simul_rail, layout_R_one_row.json; same geometry as the render agent's sweep, tools/simul_render/sim_export2.py): FIDE c02 pieces at real size, 57 mm squares,
25 mm border, the robot 38.8 mm behind its carriage stop, wrist housing solids, DGT 1001 clock, base `--raise-mm` above the table (103.3 on the rig).
    python departure_sweep.py OUT.json [--raise-mm 103.3] [--cases name,name|all] [--spec ik_chess/tests/data/departure_cases_R.json]
Output per case: ok, phase, why, the time law log of every planned leg (kind, binding, torque utilisation of the law's own check) and, from the dynamic sim, the worst |joint torque| / stall of the executed stream."""
import argparse, json, os, subprocess, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "src")]
os.environ.setdefault("MUJOCO_GL", "osmesa")


def build(fen, raise_mm):
    import chess
    from ik_chess.geometry import layout_for
    from real.wrist_housing import housing_geoms, housing_mass
    setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
    wg = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
    wm = housing_mass(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])      # the camera + bracket + housing mass (35 g ESTIMATE); the sim gave it none before #cam-mass
    b = chess.Board(fen)
    L = layout_for(0.057, "long", border=0.025, robot_white=b.turn, piece_set="fide_c02")
    sx, sy = 0.3852, 0.160
    L = L.with_(center=(0.3852, 0.488), yaw_deg=(180.0 if b.turn else 0.0), robots=((sx, sy - 0.0388, 0.0),), arm_raise=raise_mm * 1e-3, board_thick=0.020, wrist_geoms=wg, wrist_mass=wm, tray_gap=0.6,
                clock_center=(0.6632, 0.3275), clock_yaw_deg=90.0, clock_size=(0.155, 0.060, 0.0833), button_dx=0.0455, button_protrude=0.005)
    return L, b


def run_one(sp, raise_mm):
    import chess
    import numpy as np
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from ik_chess.world import SimWorld
    L, b = build(sp["fen"], raise_mm)
    w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
    w.reset_arms()
    mo = Skills(w, 0, log=None)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    t0 = time.time()
    try:
        r = pl.play(b, chess.Move.from_uci(sp["uci"]))
        ok, phase, why = bool(r.ok), r.phase, str(r.why)[:200]
    except Exception as e:      # noqa: BLE001
        ok, phase, why = False, "exception", repr(e)[:200]
    legs = [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in e.items() if k in ("kind", "T", "binding", "torque_util", "error", "static_over")} for e in getattr(mo.srv, "law_log", [])[:8]]
    return dict(name=sp["name"], san=sp.get("san"), raise_mm=raise_mm, ok=ok, phase=phase, why=why, wall_s=round(time.time() - t0), legs=legs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("--raise-mm", type=float, default=103.3); ap.add_argument("--cases", default="all")
    ap.add_argument("--spec", default=str(ROOT / "ik_chess/tests/data/departure_cases_R.json")); ap.add_argument("--one", default="")
    a = ap.parse_args()
    spec = json.loads(Path(a.spec).read_text())
    if a.one:
        sp = next(s for s in spec if s["name"] == a.one)
        print("ROW " + json.dumps(run_one(sp, a.raise_mm), default=float), flush=True)
        return
    names = [s["name"] for s in spec] if a.cases == "all" else a.cases.split(",")
    rows = []
    for n in names:
        p = subprocess.run([sys.executable, __file__, a.out, "--raise-mm", str(a.raise_mm), "--spec", a.spec, "--one", n], capture_output=True, text=True)       # one process per case: a MuJoCo world is not freed within a process
        line = next((l for l in p.stdout.splitlines() if l.startswith("ROW ")), None)
        row = json.loads(line[4:]) if line else dict(name=n, ok=False, phase="crash", why=p.stderr[-200:])
        rows.append(row)
        print(json.dumps({k: row.get(k) for k in ("name", "san", "ok", "phase", "why")}), flush=True)
    Path(a.out).write_text(json.dumps(rows, indent=1, default=float))


if __name__ == "__main__":
    main()
