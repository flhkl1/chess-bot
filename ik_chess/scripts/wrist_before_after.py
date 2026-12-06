"""Before/after the real wrist camera in the sim. usage: wrist_ba.py before|after stock|long OUT.json [name,...]
before = Layout(wrist_geoms=(), wrist_mass=()) (what every pure IK sim ran on origin/main); after = the default (Jack's measured housing + 35 g)."""
import json, os, sys, time, gc
from pathlib import Path
import numpy as np
WT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(WT / "ik_chess"), str(WT / "src")]
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
variant, which, out = sys.argv[1], sys.argv[2], sys.argv[3]
only = set(sys.argv[4].split(",")) if len(sys.argv) > 4 else None

def moves_fens(ucis):
    b = chess.Board(); res = []
    for u in ucis:
        res.append((u, b.fen())); b.push_uci(u)
    return res

RUY = moves_fens("e2e4 e7e5 g1f3 b8c6 f1b5 a7a6 b5a4 g8f6 e1g1".split())
CASES = {"stock": [(f"ruy{i+1}_{u}", f, u) for i, (u, f) in enumerate(RUY)] +
                  [("capture_exd5", moves_fens(["e2e4", "d7d5", "e4d5"])[2][1], "e4d5"),
                   ("queen_Qxd5", moves_fens(["e2e4", "d7d5", "e4d5", "d8d5"])[3][1], "d8d5"), ("king_Ke2", moves_fens(["e2e4", "e7e5", "e1e2"])[2][1], "e1e2"),
                   ("rook_Ra3", moves_fens(["a2a4", "a7a5", "a1a3"])[2][1], "a1a3"), ("bishop_Bc4", moves_fens(["e2e4", "e7e5", "f1c4"])[2][1], "f1c4")],
         "long": [("long103_e2e4", chess.STARTING_FEN, "e2e4"), ("long103_b1c3", chess.STARTING_FEN, "b1c3"), ("long103_g1f3", chess.STARTING_FEN, "g1f3")]}

def build(fen, name):
    from ik_chess.geometry import layout_for, register_piece_profiles
    if which == "long":
        sys.path.insert(0, str(WT / "ik_chess" / "scripts"))
        import departure_sweep as D
        L, b = D.build(fen, 103.3); arm = "long"; kw = dict(seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
    else:
        b = chess.Board(fen)
        pset = register_piece_profiles(str(WT / "calib" / "piece_profiles.json"))
        L = layout_for(0.02725, "short", robot_white=b.turn, border=0.015, piece_set=pset, near_gap=0.080)
        L = L.with_(hinge_gap=0.0021, board_thick=0.01352, arm_raise=0.0431)
        kw = dict(seed=3, offset_frac=0.0, arm="short")
    if variant == "ghostphys":   # as ghost, and the camera box also takes part in the physics: the old plan EXECUTED with the camera really there (it pushes pieces)
        os.environ["IK_HOUSING_PHYSICS"] = "1"; variant_ = "ghost"
    if variant in ("ghost", "ghostphys"):      # housing solids present (measured by the trace) but the planner is blind to them, no mass: the before-run with an honest housing clearance
        os.environ["IK_GHOST_HOUSING"] = "1"; L = L.with_(wrist_mass=())
    if variant == "before":
        L = L.with_(wrist_geoms=(), wrist_mass=(), wrist_contacts=())
    return L, b, kw

rows = []
for name, fen, uci in CASES[which]:
    if only and name not in only: continue
    t0 = time.time()
    from ik_chess.world import SimWorld
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from simtest import trace as _trace
    L, b, kw = build(fen, name)
    row = dict(case=name, variant=variant, housing_geoms=len(L.wrist_geoms), mass_g=1000 * (L.wrist_mass[0] if L.wrist_mass else 0))
    try:
        w = SimWorld(L, **kw); w.reset_arms()
        mo = Skills(w, 0, log=None); pl = Player(w, mo, "oracle"); pl.reset(b)
        tr = _trace.attach(w, [mo], 3, pl)
        res = pl.play(b, chess.Move.from_uci(uci))
        a = tr.arrays()
        q = a["q"]; roll = np.degrees(q[:, 4]) if len(q) else np.zeros(1)
        h = np.array(a["hclear"], float); c = np.array(a["clear"], float)
        row.update(ok=bool(res.ok), phase=res.phase, why=res.why, sim_s=round(float(res.sim_s), 2), roll_min_deg=round(float(roll.min()), 1), roll_max_deg=round(float(roll.max()), 1),
                   housing_min_mm=(None if not len(h) or np.isnan(h).all() else round(1000 * float(np.nanmin(h)), 2)),
                   housing_who=(None if not len(h) or np.isnan(h).all() else str(tr.clear_who.get(("housing", int(np.nanargmin(h)))))),
                   arm_min_clear_mm=(None if not len(c) or np.isnan(c).all() else round(1000 * float(np.nanmin(c)), 2)), ticks=len(a["t"]), held_min_mm=(None if not len(tr.hheld) or np.isnan(np.array(tr.hheld, float)).all() else round(1000 * float(np.nanmin(np.array(tr.hheld, float))), 2)), knocked=str(res.knocked), nontarget_disp_mm=round(float(res.nontarget_max_disp_mm), 1), max_tilt=round(float(res.max_tilt), 1))
        del w, mo, pl, tr
    except Exception as e:
        row.update(ok=False, phase="exception", why=f"{type(e).__name__}: {e}")
    row["wall_s"] = round(time.time() - t0, 1)
    rows.append(row); print(json.dumps(row), flush=True); gc.collect()
    Path(out).write_text(json.dumps(rows, indent=1))
