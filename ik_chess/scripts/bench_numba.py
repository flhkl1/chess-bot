"""fd vs numba on one planned move, in ONE process so the machine load hits both alike (#367): wall, time inside Kin.solve, solves, accepted %, minimum clearance, success, stream digest and the difference of the two commanded streams.
usage: bench_numba.py CASE OUT.json      CASE: stock_e2e4 | long_e2e4 | rail_f6h5 | capture   (the section 7f scenarios of docs/MOTION_CACHE.md)"""
import gc
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

import matrix_check as MC  # noqa: E402
import scorecard as SC  # noqa: E402
from ik_chess import arm as A  # noqa: E402
from ik_chess import ik_numba as N  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from simtest import trace as T  # noqa: E402

case, out = sys.argv[1:3]
NUMERIC = getattr(Kin, "solve_numeric", None) or Kin.solve          # the default solver, whichever IK_SOLVER selected


def build():
    if case in ("stock_e2e4", "capture", "long_e2e4"):
        arm, board = ("long", "b57") if case == "long_e2e4" else ("stock", "team27")
        L = SC.make_layout(arm, board, MC.resolve_set("measured"), SC.NEAR_GAP[(arm, board)], SC.RISER_MM.get((arm, board), 5.5) * 1e-3, "team")
        w = SimWorld(L, seed=1, arm=MC.ARMS[arm], offset_frac=0.0, knight_tidy=True)
        fen, uci = (chess.STARTING_FEN, "e2e4") if case != "capture" else ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "e4d5")
        b = chess.Board(fen)
        w.setup(b)
        w.reset_arms()
        mos = [Skills(w, k, log=None) for k in range(2)]
        for m in mos:
            m.tilts = tuple(t for t in m.tilts if abs(t) <= 15.0)
    else:
        import games
        import rail_bwood
        from real.wrist_housing import housing_geoms
        setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
        WG = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
        J = json.loads((ROOT / "hardware/simul_rail/layout_Bwood_lean.json").read_text())
        fen, uci, _ = games.position("immortal", 13)
        L, bd = rail_bwood.build(J, 2, None)
        b = chess.Board(fen)
        L = L.with_(robot_white=(bool(b.turn),), yaw_deg=(180.0 if bd["row"] == 1 else 0.0) + (180.0 if b.turn else 0.0), wrist_geoms=WG)
        Skills.RAIL_V, Skills.RAIL_A = 0.07, 0.4
        w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
        w.setup(b)
        w.reset_arms()
        mos = Skills(w, 0, log=None)
        mos.at_home = True
    return w, mos, b, uci


def run(solver):
    inner = {"fd": NUMERIC, "numba": N.solve}[solver]
    Kin.solve = inner
    w, mos, b, uci = build()
    ml = mos if isinstance(mos, list) else [mos]
    st = dict(n=0, t=0.0, fail=0)

    def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        t0 = time.perf_counter()
        r = inner(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        st["t"] += time.perf_counter() - t0
        st["n"] += 1
        st["fail"] += int(not (r[1] < 6e-4 and r[2] < 2.0 and abs(r[3]) < 0.07))
        return r
    Kin.solve = solve
    pl = Player(w, mos, "oracle")
    pl.reset(b)
    tr = T.attach(w, ml, 3, pl)
    t0 = time.perf_counter()
    try:
        r = pl.play(b, chess.Move.from_uci(uci))
        ok, why = bool(r.ok), str(getattr(r, "why", ""))
    except Exception as e:
        ok, why = False, f"EXCEPTION {type(e).__name__}: {e}"
    wall = time.perf_counter() - t0
    Kin.solve = inner
    a = tr.arrays()
    res = dict(solver=solver, ok=ok, why=why[:200], wall_s=round(wall, 2), solve_s=round(st["t"], 2), solves=st["n"], accepted_pct=round(100 * (1 - st["fail"] / max(st["n"], 1)), 1),
               min_clear_mm=round(float(np.nanmin(a["clear"])) * 1000, 3), ticks=len(a["t"]), digest=tr.digest()[:16], _q=a["q_cmd"], _tcp=a["tcp"])
    print(json.dumps({k: v for k, v in res.items() if not k.startswith("_")}), flush=True)
    del w, mos, pl, tr
    gc.collect()
    return res


if os.environ.get("IK_SOLVER"):
    print("note: IK_SOLVER =", os.environ["IK_SOLVER"], "(the 'fd' row uses", NUMERIC.__module__ + "." + NUMERIC.__qualname__, ")", flush=True)
_A = np.array([[0, 0, 1.0], [0, 1.0, 0], [1.0, 0, 0], [0, 0, 1.0], [0, 1.0, 0]])          # compile (or load the cache of) the kernel before timing it
t0 = time.perf_counter()
N._solve(np.array([.3, .1, .05]), .4, 10., np.zeros(5), 60, 3e-4, -3 * np.ones(5), 3 * np.ones(5), np.zeros(2), _A, _A * .1, np.array([.3, .1, .2]), np.array([0, 0, -1.0]), np.array([-1.0, 0, 0]))
print(f"numba kernel ready in {time.perf_counter() - t0:.1f} s (compile or cache load, excluded from the timings)", flush=True)
a = run("fd")
b = run("numba")
d = dict(case=case, fd={k: v for k, v in a.items() if not k.startswith("_")}, numba={k: v for k, v in b.items() if not k.startswith("_")}, speedup_solver=round(a["solve_s"] / max(b["solve_s"], 1e-9), 2), speedup_wall=round(a["wall_s"] / max(b["wall_s"], 1e-9), 2),
         bit_identical_plan=a["digest"] == b["digest"])
if a["ticks"] == b["ticks"]:
    d["cmd_joint_diff_rad_max"] = float(np.abs(a["_q"] - b["_q"]).max())
    d["tcp_stream_diff_mm_max"] = float(np.linalg.norm(a["_tcp"] - b["_tcp"], axis=1).max() * 1000)
json.dump(d, open(out, "w"), indent=1)
print(json.dumps(d), flush=True)
