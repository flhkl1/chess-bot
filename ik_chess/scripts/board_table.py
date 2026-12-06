"""Per-board facts next to the sweep failures (layout only, no world): station, piece set, clock position relative to the station, and for the hop squares the distance and bearing from the pan axis at the station. python board_table.py"""
import sys, json, importlib.util as u, numpy as np
from pathlib import Path
ROOT = str(Path(__file__).resolve().parents[2]); sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
J = R.J
seam = J["table"]["y1"] / 2
fail = {3: "g8-f8 (jaw closed on nothing); b1-c1 22 mm, f1-g1 12 mm", 5: "h8-g8 (torque path 4.2 mm); c1-d1 40 mm, e1-f1 30 mm", 7: "h1-h8 (jaw closed on nothing); e1-f1 12 mm", 0: "b8-a8 (a8 619 mm out)", 4: "h1-h8 (h8 628 mm out)", 1: "none", 2: "none", 6: "none"}
for bi in range(8):
    L, bd = R.rb.build(J, bi)
    st = np.array([bd["centre_x"] - 170.0, seam])
    ps = R.rb.BW_SETS[bd["row"] - 1][bd["index"]]
    ck = next(c for c in J["clocks"] if c["board"] == f"row{bd['row']}_{bd['index']}")
    th = np.deg2rad(L.robots[0][2]); fwd = np.array([-np.sin(th), np.cos(th)]); left = np.array([-fwd[1], fwd[0]])
    def pb(sq):
        d = np.asarray(L.square_xy(sq), float) * 1000 - st
        return round(float(np.linalg.norm(d))), round(float(np.degrees(np.arctan2(left @ d, fwd @ d))), 1)
    cdx = ck["x"] - st[0]
    print("BT", json.dumps(dict(board=bi, row=bd["row"], idx=bd["index"], mm=bd["square_mm"], set=ps, kind=bd["kind"], thick=bd["thickness_mm"], clock_dx_from_station_mm=round(cdx), clock_side="+x (ahead)" if cdx > 0 else "-x (behind)",
        corners_dist_bearing={s: pb(s) for s in ("a1", "h1", "a8", "h8")}, first_failure=fail[bi])), flush=True)
