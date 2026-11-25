"""Does a different carriage stop (and base yaw) make the lean-B-wood moves plan with Jack's wrist housing on? (issue #267, #221)

    python scripts/rail_stop_search.py scan BOARD FEN UCI OUT.json [--dx -0.12,...,0.12] [--yaw -10,-5,0,5,10]
    python scripts/rail_stop_search.py play BOARD FEN UCI OUT.json [--dx ...] [--yaw ...]

scan: for every (base yaw offset, stop offset dx from abeam) place the carriage there and plan the GRASP of the moved piece (plan_descent over the same bump tiers as pick): clearance, tilt, jaw yaw, blocked.
play: the full move (pick, carriage hop, place) with every `rail_to` stop shifted by dx and the base yawed by `yaw` degrees about the pan axis: ok / phase / why. The housing is the measured one (calib/ik_real.json).
Lean B-wood layout hardware/simul_rail/layout_Bwood_lean.json, the repro of tools/simul_render/sim_export3.py (carriage at the servo profile 0.07 m/s, 0.4 m/s2). One world at a time; gc between."""
import argparse
import gc
import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parents[1]), str(ROOT / "ik_chess"), str(HERE.parent)]
import chess  # noqa: E402
import rail_bwood  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from real.wrist_housing import housing_geoms  # noqa: E402


class Shifted(Skills):
    dx = 0.0

    def rail_target(self, xy):
        x = super().rail_target(xy)
        if x is None:
            return None
        r = self.rb["rail"]
        return float(np.clip(x + self.dx, r["lo"], r["hi"]))


def make_R(fen, yaw_off, dx):
    """#221: the simul-rail layout R, board 0, stop 0 scene of departure_sweep.py (fixed base on the carriage stop), shifted by dx along the rail (world x) and yawed about the pan axis."""
    import departure_sweep
    L, b = departure_sweep.build(fen, 103.3)
    x, y, yaw = L.robots[0]
    pan = L.robot_pan_axis(0) + np.array([dx, 0.0])
    yaw2 = yaw + yaw_off
    c, s = np.cos(np.deg2rad(yaw2)), np.sin(np.deg2rad(yaw2))
    base = pan - np.array([-s * 0.0388, c * 0.0388])
    L = L.with_(robots=((float(base[0]), float(base[1]), float(yaw2)),))
    w = SimWorld(L, seed=11, offset_frac=0.02, arm="long", knight_tidy=True)
    w.reset_arms()
    return w, b


def make(J, board, fen, yaw_off, housing=True):
    setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
    WG = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
    L, bd = rail_bwood.build(J, board, None)
    b = chess.Board(fen)
    byaw = (180.0 if bd["row"] == 1 else 0.0) + (180.0 if b.turn else 0.0)
    L = L.with_(robot_white=(bool(b.turn),), yaw_deg=byaw)
    if housing:
        L = L.with_(wrist_geoms=WG)
    if yaw_off:                                           # rotate the base about the PAN AXIS (the carriage stays on the beam)
        x, y, yaw = L.robots[0]
        pan = L.robot_pan_axis(0)
        yaw2 = yaw + yaw_off
        c, s = np.cos(np.deg2rad(yaw2)), np.sin(np.deg2rad(yaw2))
        base = pan - np.array([c * 0.0 - s * 0.0388, s * 0.0 + c * 0.0388])
        L = L.with_(robots=((float(base[0]), float(base[1]), float(yaw2)),))
    Skills.RAIL_V, Skills.RAIL_A = 0.07, 0.4
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
    w.setup(b)
    w.reset_arms()
    return w, b


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["scan", "play"])
    ap.add_argument("board", type=int); ap.add_argument("fen"); ap.add_argument("uci"); ap.add_argument("out")
    ap.add_argument("--dx", default="-0.12,-0.08,-0.04,0,0.04,0.08,0.12")
    ap.add_argument("--yaw", default="-8,-4,0,4,8")
    ap.add_argument("--no-housing", action="store_true"); ap.add_argument("--layout-R", action="store_true", help="#221 scene (layout R, stop 0, fixed base shifted by dx)")
    a = ap.parse_args()
    J = json.loads((ROOT / "hardware/simul_rail/layout_Bwood_lean.json").read_text())
    rows = []
    mv = chess.Move.from_uci(a.uci)
    for yw in [float(v) for v in a.yaw.split(",")]:
        if a.mode == "scan":
            w, b = make(J, a.board, a.fen, yw, not a.no_housing)
            mo = Shifted(w, 0, log=None)
            name = next(n for n, wh in w.where.items() if wh == ("sq", chess.square_name(mv.from_square)))
            c_xy = np.asarray(w.L.square_xy(chess.square_name(mv.from_square)), float)
            for dx in [float(v) for v in a.dx.split(",")]:
                mo.dx = dx
                x_t = mo.rail_target(c_xy)
                w.set_rail(0, x_t)
                mo.at_home = True
                mo._ready = None
                row = dict(board=a.board, uci=a.uci, yaw=yw, dx=dx, stop_x=round(x_t, 4))
                try:
                    seed = mo.ready_pose()[:5]
                    best = None
                    for bump in (0.0, 0.003, 0.006):
                        mo.gh_bump = bump
                        p = mo.plan_descent(name, c_xy, seed, mo.z_top)
                        if p is not None and (best is None or (not p.get("blocked") and best.get("blocked")) or (p["clear"] > best["clear"] and bool(p.get("blocked")) == bool(best.get("blocked")))):
                            best = p
                        if p is not None and not p.get("blocked"):
                            break
                    row.update(ok=bool(best is not None and not best.get("blocked")), clear_mm=None if best is None else round(best["clear"] * 1000, 2), tilt=None if best is None else best["tilt"],
                               jaw_yaw_deg=None if best is None else round(float(np.degrees(best["yaw"]))), nb_mm=None if best is None else round(float(best.get("nb", 9)) * 1000, 2))
                except Exception as e:  # noqa: BLE001
                    row.update(ok=False, err=repr(e)[:160])
                print(json.dumps(row), flush=True)
                rows.append(row)
            if hasattr(mo, "close"):
                mo.close()
            del w, mo
            gc.collect()
        else:
            for dx in [float(v) for v in a.dx.split(",")]:
                if a.layout_R:
                    w, b = make_R(a.fen, yw, dx)
                    mo = Skills(w, 0, log=None)
                else:
                    w, b = make(J, a.board, a.fen, yw, not a.no_housing)
                    mo = Shifted(w, 0, log=None)
                    mo.dx = dx
                pl = Player(w, mo, "oracle")
                pl.reset(b)
                row = dict(board=a.board, uci=a.uci, yaw=yw, dx=dx)
                try:
                    r = pl.play(b, mv)
                    row.update(ok=bool(r.ok), phase=r.phase, why=str(r.why)[:200], err_mm=float(r.err_mm), knocked=[str(k) for k in r.knocked], rail_x=float(w.rail_x(0)))
                except Exception as e:  # noqa: BLE001
                    row.update(ok=False, phase="exception", why=repr(e)[:200])
                print(json.dumps(row), flush=True)
                rows.append(row)
                if hasattr(mo, "close"):
                    mo.close()
                del w, mo, pl
                gc.collect()
    Path(a.out).write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
