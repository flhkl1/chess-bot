import os, sys, traceback
from pathlib import Path
import numpy as np, pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion as MO
from ik_chess.motion import Skills
from simtest import band

@pytest.mark.parametrize("settle", [False, True])
@pytest.mark.parametrize("typ", ["pawn", "knight", "bishop", "rook", "queen", "king"])
def test_probe(typ, settle, monkeypatch):
    monkeypatch.delenv("IK_NOSLIP", raising=False)
    MO.PRECLOSE_SETTLE = settle
    w = band.build_world("polyhaven_staunton", os.environ.get("PROBE_ARM", "long"), 5)
    L = w.L
    print("SPARE", {n: (w.where.get(n), [round(1000*float(x),1) for x in w.pos(n)]) for n in w.names if n.startswith("w_Q_")})
    name = min([n for n in w.names if n.startswith("w_" + band.TYPES[typ] + "_") and w.meta["piece_start"].get(n) is not None], key=lambda n: abs("abcdefgh".index(w.meta["piece_start"][n][0]) - 3.5))
    for where in ("start", "c4", "f4"):
        w.reset_arms()
        if where != "start":
            w.put(name, L.square_xy(where), w.start_yaw(name))
        mo = Skills(w, 0)
        c = np.array(w.pos(name)[:2], float)
        try:
            mo.pick(name, c)
        except Exception as e:                    # noqa: BLE001
            print(f"GRIP {typ} settle={settle} {where}: PICK FAILED {type(e).__name__}: {str(e)[:120]}")
            continue
        gp = mo.grasp_plan
        yaw = float(gp["yaw"])
        j = np.array([np.cos(yaw), np.sin(yaw)]); n = np.array([-j[1], j[0]])
        plan_tcp = np.asarray(mo.kin.fk(gp["qs"][-1])[0], float)
        act_tcp = np.asarray(w.d.site_xpos[mo.rb["site"]], float)
        pc = np.array(w.pos(name)[:2], float)
        d = act_tcp - plan_tcp
        f = lambda v: round(1000 * float(v), 2)
        print(f"GRIP {typ} settle={settle} {where}: plan TCP z above board {f(plan_tcp[2] - L.board_top)} actual {f(act_tcp[2] - L.board_top)} (dz {f(d[2])}); TCP-plan along closing axis {f(d[:2] @ j)} along pad {f(d[:2] @ n)}; "
              f"piece centre vs start: shift along j {f((pc - c) @ j)} along n {f((pc - c) @ n)}; piece centre vs actual TCP along j {f((pc - act_tcp[:2]) @ j)} n {f((pc - act_tcp[:2]) @ n)}; piece tilt {w.tilt_deg(name):.1f}; settles {getattr(mo, 'settle_log', None)}")
