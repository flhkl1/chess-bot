"""#220 M4: the simul round-robin, simulated. One arm on the rail serves several boards in turn.

    python scripts/simul_orchestrate.py OUT.json --boards 0,1,2 --rounds 2 [--sigma-mm 1.2] [--seed 1] [--no-slides]

Per visit: drive to the board's station (closed loop on the stand-in localiser: STS3215 driver on the simulated bus + belt error model, stand-in GroundTruthLocalizer at --sigma-mm), read the board (ORACLE
perception: not the camera yet), apply the scripted opponent's reply (a random legal NON-capturing move: a captured robot piece would need the human-keeps-captures flow), let the engine (stockfish depth 1) pick
the robot's move, plan with slides (Skills.enable_slides, real travel limits), execute, verify the board against the python-chess state. Run it with the realistic servo (#480 default) and IK_CALIB_ERR=<seed>.

What this does NOT model: each visit REBUILDS the board's world from the FEN (piece offsets and the graveyard slot count do not persist between visits); only ONE board's world exists at a time (neighbours are
static obstacles, as in rail_bwood.py); the carriage's travel between boards is driven by the carriage + localiser model and the twin follows its true position."""
import argparse
import gc
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / "src" / "robot"))
import chess  # noqa: E402
import chess.engine  # noqa: E402
from carriage_driver import CarriageConfig  # noqa: E402
from rail_bwood import build  # noqa: E402
from rail_carriage import BeltErrorModel, LAYOUT_CFG, LOOP_CFG, LoopRailAxis, SimCarriage  # noqa: E402
from table_localizer import GroundTruthLocalizer  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.rail_stops import Limits  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

LAYOUT = HERE.parents[1] / "hardware" / "simul_rail" / "layout_Bwood_lean.json"


def apply_opponent(w, pl, b, mv):
    """The human moves a piece while the robot is away: put it on the destination square (non-capturing moves only)."""
    f, t = chess.square_name(mv.from_square), chess.square_name(mv.to_square)
    name = pl.sq2name[f]
    w.put(name, w.L.square_xy(t), yaw=w.start_yaw(name))
    pl.sq2name[t] = pl.sq2name.pop(f)
    b.push(mv)


def occupancy_errors(w, b):
    truth = set(w.truth_squares().keys())
    want = {chess.square_name(s) for s in b.piece_map()}
    return sorted(truth ^ want)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--boards", default="0,1,2")
    ap.add_argument("--rounds", type=int, default=2)
    ap.add_argument("--sigma-mm", type=float, default=1.2)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-slides", action="store_true")
    ap.add_argument("--engine", default="stockfish", help="stockfish (depth 1) or first (the first legal move: no engine needed, used by the smoke test)")
    a = ap.parse_args(argv)
    J = json.loads(LAYOUT.read_text())
    boards = [int(v) for v in a.boards.split(",")]
    lim = Limits.from_layout()                                  # the 10 ft table's COMMANDABLE pan-axis range (layout_10ft_D.json), not the 8 ft numbers
    cfg = LAYOUT_CFG()
    car = SimCarriage(BeltErrorModel(seed=a.seed), table_x0_mm=lim.lo_mm, cfg=cfg)     # homed at the -x end stop: table x = lim.lo
    loc = GroundTruthLocalizer(car.pose_truth, sigma_x_mm=a.sigma_mm, seed=a.seed + 7)
    rng = np.random.default_rng(a.seed)
    eng = chess.engine.SimpleEngine.popen_uci("stockfish") if a.engine == "stockfish" else None
    state = {bi: chess.Board() for bi in boards}
    rows = []
    try:
        for rnd in range(a.rounds):
            for bi in boards:
                b = state[bi]
                t_wall, t_car0 = time.time(), car.clk.t
                row = dict(round=rnd, board=bi)
                L, bd = build(J, bi, graveyard=True)
                sx = bd["centre_x"]                                   # mm: the layout's rail coordinate 0 is abreast of the board's centre
                w = SimWorld(L, seed=7 + bi, arm="ext:140,150", offset_frac=0.0)
                w.setup(b)
                w.reset_arms()
                mo = Skills(w, 0, log=None)
                mo.set_travel(lim, sx)
                if not a.no_slides:
                    mo.enable_slides()
                axis = LoopRailAxis(car, loc, origin_mm=sx)
                mo.rail_driver = axis
                w.set_rail(0, float(np.clip(axis.refresh(), *mo.rail_travel())))         # the twin starts where the carriage was localised
                pl = Player(w, mo, "oracle")
                pl.reset(b)
                try:
                    if rnd > 0:                                      # the human replied while the robot was away
                        opp = [m for m in b.legal_moves if not b.is_capture(m)]
                        if opp:
                            apply_opponent(w, pl, b, opp[int(rng.integers(len(opp)))])
                    if b.is_game_over():
                        row.update(ok=False, phase="game_over")
                    else:
                        mo.rail_to(np.asarray(w.L.center, float))      # go to the station, localise (closed loop)
                        mv = eng.play(b, chess.engine.Limit(depth=1)).move if eng else sorted(b.legal_moves, key=lambda m: m.uci())[0]
                        row["move"] = mv.uci()
                        r = pl.play(b, mv, clock=False)                  # no chess clocks (user 12-05)
                        if r.ok:
                            b.push(mv)
                        bad = occupancy_errors(w, b) if r.ok else None
                        row.update(ok=bool(r.ok) and not bad, play_ok=bool(r.ok), phase=r.phase, why=str(r.why)[:200], err_mm=float(r.err_mm), sim_s=round(float(r.sim_s), 1), occupancy_mismatch=bad)
                except Exception as e:  # noqa: BLE001
                    row.update(ok=False, phase="exception", why=repr(e)[:240])
                row.update(station_x_mm=round(sx + 1000 * mo.rail_station(), 1), clamped=bool(abs(mo.rail_station() - (mo.rail_target(np.asarray(w.L.center, float)) + float(mo.station_dx if mo.station_dx is not None else getattr(w.L, "station_dx", 0.0)))) > 1e-6), carriage_true_mm=round(car.table_x_mm, 2),
                           carriage_s=round(car.clk.t - t_car0, 1), loop_moves=len(axis.moves), loop_tries=[m.tries for m in axis.moves], loop_converged=all(m.converged for m in axis.moves),
                           slides=[(round(s[2]), ) for s in (mo.stop_chooser.log if mo.stop_chooser else [])], carry_slides=mo.slides_carried, wall_s=round(time.time() - t_wall))
                rows.append(row)
                print(json.dumps(row), flush=True)
                if hasattr(mo, "close"):
                    mo.close()
                del w, mo, pl
                gc.collect()
    finally:
        if eng:
            eng.quit()
    n_ok = sum(1 for r in rows if r.get("ok"))
    summ = dict(visits=len(rows), ok=n_ok, rate=round(n_ok / max(len(rows), 1), 3), mean_wall_s=round(float(np.mean([r["wall_s"] for r in rows])), 1) if rows else None,
                mean_sim_s=round(float(np.mean([r.get("sim_s", 0.0) for r in rows])), 1) if rows else None, sigma_mm=a.sigma_mm)
    print("SUMMARY", json.dumps(summ), flush=True)
    Path(a.out).write_text(json.dumps(dict(summary=summ, rows=rows), indent=1))


if __name__ == "__main__":
    main()
