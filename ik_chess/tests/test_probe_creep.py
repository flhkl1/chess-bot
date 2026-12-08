import os, sys
from pathlib import Path
import numpy as np, pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion as MO
from ik_chess.motion import Skills
from simtest import band

@pytest.mark.parametrize("settle", [False, True])
@pytest.mark.parametrize("typ", ["knight", "rook", "bishop", "king", "queen"])
def test_probe(typ, settle, monkeypatch):
    monkeypatch.delenv("IK_NOSLIP", raising=False)
    MO.PRECLOSE_SETTLE = settle
    w = band.build_world("polyhaven_staunton", "long", 5)
    name = min([n for n in w.names if n.startswith("w_" + band.TYPES[typ] + "_")], key=lambda n: abs("abcdefgh".index(w.meta["piece_start"][n][0]) - 3.5))
    w.reset_arms()
    mo = Skills(w, 0); srv = mo.srv
    mo.pick(name, w.pos(name)[:2])
    qc = srv.q_cmd.copy()
    for _ in range(int(1.0 / srv.dt)):
        srv.tick(qc)
    def rel():
        R = w.d.xmat[mo.rb["gbody"]].reshape(3, 3)
        return R.T @ (w.pos(name) - w.d.site_xpos[mo.rb["site"]])
    p0 = rel(); tr = []
    for k in range(7):
        for _ in range(int(1.0 / srv.dt)):
            srv.tick(qc)
        tr.append(round(1000 * float(np.linalg.norm(rel() - p0)), 3))
    print(f"CREEP {typ} settle={settle}: per-second drift mm {tr}; p0 mm {np.round(1000*p0,2)}; hold {mo.hold_log[-1:]}; grasp {mo.grasp_log[-1:]}; settles {getattr(mo,'settle_log',None)}")
