"""Where is the piece that tilted when a game stopped: on the board or in a side tray? Reads the end of a game trace (the failing ply's frames
are in the trace although not in the log) and the first frame in which the piece stops being upright.

  python where_tilted.py --pin data/ikteach/pin --case data/ikteach/chunk05/g013:w_N_0 --case ...
"""
import argparse
import pickle
import sys
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--pin", type=Path, required=True)
ap.add_argument("--case", action="append", required=True, help="<prefix>:<piece name>")
a = ap.parse_args()
sys.path.insert(0, str(a.pin / "ik_chess"))
import mujoco  # noqa: E402

from ik_chess import scene  # noqa: E402

for case in a.case:
    prefix, name = case.rsplit(":", 1)
    z = np.load(prefix + ".trace.npz", allow_pickle=False)
    meta = pickle.loads(z["meta"].tobytes())
    L = meta["layout"]
    model, _ = scene.build(L, arm=meta["arm"], style=meta["style"])
    b = model.body(name)
    adr = model.joint(b.jntadr[0]).qposadr[0]
    Q = z["q"]
    d = mujoco.MjData(model)
    half = 4 * L.square
    c = np.asarray(L.center, float)

    def state(q):
        p = q[adr:adr + 3]
        quat = q[adr + 3:adr + 7]
        upcos = 1 - 2 * (quat[1] ** 2 + quat[2] ** 2)               # z-axis of the piece vs world z
        inside = abs(p[0] - c[0]) <= half and abs(p[1] - c[1]) <= half
        return p, float(np.degrees(np.arccos(np.clip(upcos, -1, 1)))), inside
    p_end, tilt_end, in_end = state(Q[-1])
    tilted = [i for i in range(len(Q)) if state(Q[i])[1] > 20]
    first = tilted[0] if tilted else None
    where_first = None
    if first is not None:
        pf, tf, inf = state(Q[first])
        where_first = ("board" if inf else "tray/off-board", np.round((pf - np.r_[c, 0])[:2] * 1000, 0).tolist(), round(tf, 1), int(z["ply"][first]), first)
    print(f"{Path(prefix).parent.name}/{Path(prefix).name} {name}: end {'ON BOARD' if in_end else 'OFF BOARD (tray)'} tilt {tilt_end:.0f} deg, z {p_end[2] * 1000:.0f} mm, "
          f"offset from board centre {np.round((p_end - np.r_[c, 0])[:2] * 1000, 0).tolist()} mm; first tilted>20deg frame: {where_first}; board half-width {half * 1000:.0f} mm", flush=True)
