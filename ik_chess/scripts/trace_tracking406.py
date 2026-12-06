"""#406: why does the first pick of a far square trip the tracking guard at a pan axis 75 mm from the playing area (and not at 80 mm and up)?
The guard (arm.py `_monitor`) freezes the arm when the TCP is off the PLANNED TCP by more than cap = max(3 mm, min(60 mm, planned clearance - 2 mm)) for 5 ticks, the clearance being the planned
path's distance to the pieces, the clock and the trays at that tick. This trace logs, for the first pick of SQUARE on the single 57 mm board (layout_for(0.057, ext:140,150, near_gap=GAP, border 0.025)):
per control tick the joint lag (rad, max over joints), the TCP deviation (mm), the clearance (mm), and at the trip the nearest obstacle (geom names) and the pose. Compares gaps given on the command line.
Usage: python trace_tracking406.py SQUARE GAP_MM [GAP_MM ...]   (stiff pads 0.8; the shoulder spring is the tree's)"""
import sys, os, json, gc
from pathlib import Path
import numpy as np
import chess
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
from ik_chess.geometry import layout_for
from ik_chess import scene
SQ = sys.argv[1]
for gap_mm in [float(g) for g in sys.argv[2:]]:
    L = layout_for(0.057, "ext:140,150", near_gap=gap_mm / 1000.0, border=0.025, robot_white=True, piece_set="fide_c02")
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)          # the tree's DEFAULT pads: plain main = soft pads at mu 0.3; main + #368 = stiff pads at mu 0.8
    b = chess.Board(None); b.set_piece_at(chess.parse_square(SQ), chess.Piece(chess.PAWN, chess.WHITE))
    w.setup(b); w.reset_arms()
    mo = Skills(w, 0, log=None); mo.clear_search = True
    srv = mo.srv
    srv.track_log = []
    name = next(n for n, v in w.where.items() if v == ("sq", SQ))
    res = dict(gap_mm=gap_mm, sq=SQ, reach_mm=round(float(np.linalg.norm(np.asarray(L.square_xy(SQ), float) - np.asarray(w.kins[0].pan_xy)) * 1000)))
    try:
        mo.pick(name, np.asarray(w.pos(name)[:2], float))
        res["pick"] = "ok"
    except Fail as e:
        res["pick"] = [e.phase, str(e)[:160]]
        q = srv.q()
        d, who = mo.cl.min_dist(q, None, None, ignore=((mo.focus,) if mo.focus else ()), detail=True, floor=False, inflate=False)
        res["trip_nearest_obstacle"] = dict(clearance_mm=round(float(d) * 1000, 2), geoms=[str(x) for x in who] if who else None)
        res["trip_tcp_mm"] = [round(float(v) * 1000, 1) for v in srv.d.site_xpos[srv.rb["site"]]]
        res["trip_q_deg"] = [round(float(np.degrees(v)), 1) for v in q]
    tl = np.array(srv.track_log, float) if srv.track_log else np.zeros((0, 3))
    if len(tl):
        fin = np.isfinite(tl[:, 2])
        res["ticks"] = int(len(tl)); res["max_joint_lag_rad"] = round(float(tl[:, 0].max()), 4); res["max_tcp_dev_mm"] = round(float(tl[:, 1].max() * 1000), 2)
        res["min_planned_clearance_mm"] = round(float(tl[fin, 2].min() * 1000), 2) if fin.any() else None
        res["ticks_with_cap_below_8mm"] = int(((np.maximum(0.003, np.minimum(0.06, tl[:, 2] - 0.002)) < 0.008) & fin).sum())
        i = int(np.argmax(tl[:, 1]))
        res["at_max_dev"] = dict(tick=i, lag_rad=round(float(tl[i, 0]), 4), dev_mm=round(float(tl[i, 1] * 1000), 2), clearance_mm=round(float(tl[i, 2] * 1000), 2) if np.isfinite(tl[i, 2]) else None)
    print("TR", json.dumps(res), flush=True)
    del w, mo; gc.collect()
