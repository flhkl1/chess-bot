"""#345: executed far-corner / extreme-square hops with the cable-chain loop and the plate-front bracket as collision boxes (rail_bwood.build with CHAIN_LOOP_MM = 72 or 88; SIMUL_RAIL_BUILD.md page 6.2a, PR #463) at their manual positions.
Per square: a new world (carriage at station dx), the pawn on the square; OUT hop (pick, put 2 ranks inward, go_home) and BACK hop (re-pick, put down on the square, go_home); pass = both hops upright (<3 deg) within 5 mm and no Fail. At every control tick the minimum
distance (mm) between every arm geom (and the wrist housing when WRIST_HOUSING=1) and each of the two chain boxes is tracked: negative = contact. Reports per square the minimum clearance to the loop and to the bracket over the run (planner included: a refused plan shows as a Fail).
Usage: python chain_check.py BOARD DX_MM DY_MM SQUARES [--b0mm 57]   (env: CHAIN_LOOP_MM, CHAIN_DX_MM = DX_MM is set here, LIFT_FLOOR_DEG, IK_SERVO, WRIST_HOUSING)"""
import sys, os, json, gc, importlib.util as u
from pathlib import Path
import numpy as np
import chess
import mujoco
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess"); sys.path.insert(0, ROOT + "/ik_chess/scripts")
bi, DXM, DYM, SQS = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), sys.argv[4].split(",")
os.environ["CHAIN_DX_MM"] = str(DXM)
if os.environ.get("LIFT_FLOOR_DEG"):
    from ik_chess import scene as _scene
    _scene.LIFT_PLAN_LIMIT_LONG = float(np.radians(float(os.environ["LIFT_FLOOR_DEG"])))
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
if "--b0mm" in sys.argv:
    mm = float(sys.argv[sys.argv.index("--b0mm") + 1])
    for b_ in R.J["boards"]:
        if (b_["row"], b_["index"]) == (1, 0):
            hw = 4 * mm + b_["border_mm"]; b_.update(square_mm=mm, y_far=round(b_["y_near"] - 2 * hw, 1), x_left=b_["centre_x"] - hw, x_right=b_["centre_x"] + hw)
DX, DY = DXM / 1000.0, DYM / 1000.0


def inward(sq):
    r = int(sq[1]); return sq[0] + str(r + 2 if r <= 4 else r - 2)


def make():
    L, bd = R.rb.build(R.J, bi)
    if DY:
        x, y, th = L.robots[0]
        L = L.with_(robots=((x, y + (DY if bd["row"] == 1 else -DY), th),))
    if os.environ.get("WRIST_HOUSING") == "1":
        import json as _j
        from real.wrist_housing import housing_geoms
        spec = _j.loads(Path(ROOT + "/calib/ik_real.json").read_text())["setup"]["wrist_housing"]
        L = L.with_(wrist_geoms=housing_geoms(Path(ROOT + "/calib/wrist_hand_eye.json"), spec))
    return SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0), L, bd


def hop(w, L, mo, name, to, tag, track):
    mo.gh_bump = 0.0; mo.focus = None; mo._kind = "move"; mo.est_xy = None; mo._placed = None; mo._reach = {}
    rec = dict(tag=tag, to=to)
    try:
        mo.pick(name, np.asarray(w.pos(name)[:2], float))
        mo.place(np.asarray(L.square_xy(to), float), where=("sq", to))
        mo.srv.wait(0.5)
        mo.go_home()
        rec["err_mm"] = round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(L.square_xy(to))) * 1000), 2)
        rec["rest_tilt_deg"] = round(float(w.tilt_deg(name)), 1)
        rec["ok"] = bool(rec["err_mm"] < 5.0 and rec["rest_tilt_deg"] < 3.0)
    except Fail as e:
        rec.update(ok=False, fail=[e.phase, str(e)[:200]])
    return rec


commit = os.popen(f"git -C {ROOT} rev-parse --short HEAD 2>/dev/null").read().strip()
for sq in SQS:
    w, L, bd = make()
    n = len(L.extra_statics)
    nm = 9 if os.environ.get("MAST") == "1" else 0          # the mast adds 9 boxes AFTER the chain's 2 (rail_bwood.build)
    loop_g = mujoco.mj_name2id(w.m, mujoco.mjtObj.mjOBJ_GEOM, f"xs{n - nm - 2}"); brk_g = mujoco.mj_name2id(w.m, mujoco.mjtObj.mjOBJ_GEOM, f"xs{n - nm - 1}")
    mast_gs = [mujoco.mj_name2id(w.m, mujoco.mjtObj.mjOBJ_GEOM, f"xs{n - nm + i}") for i in range(nm)]
    b = chess.Board(None); b.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PAWN, chess.WHITE))
    w.setup(b); w.reset_arms(); w.set_rail(0, DX)
    mo = Skills(w, 0, log=None); mo.station_dx = DX; mo.clear_search = True
    name = next(nm for nm, v in w.where.items() if v == ("sq", sq))
    arm_geoms = [int(g) for g in mo.cl.arm_g.tolist()]
    track = dict(loop=1e9, brk=1e9, loop_who=None, brk_who=None, mast=1e9, mast_who=None, mast_box=None)
    fromto = np.zeros(6)

    def hook(srv, _t=track):
        for gid in mast_gs:                                   # arm geoms vs the 7 mast boxes (post, crossbar, 4 cameras, bracket)
            for g in arm_geoms:
                d_ = mujoco.mj_geomDistance(w.m, w.d, g, gid, 0.2, fromto)
                if d_ < _t["mast"]:
                    _t["mast"] = d_; _t["mast_who"] = w.m.geom(g).name or w.m.body(w.m.geom_bodyid[g]).name; _t["mast_box"] = ["post", "cross_arm", "bar+y", "bar-y", "cam1", "cam2", "cam3", "cam4", "bracket"][mast_gs.index(gid)]
        for key, gid in (("loop", loop_g), ("brk", brk_g)):
            dmin, who = 1e9, None
            for g in arm_geoms:
                d_ = mujoco.mj_geomDistance(w.m, w.d, g, gid, 0.2, fromto)
                if d_ < dmin:
                    dmin, who = d_, g
            if dmin < _t[key]:
                _t[key] = dmin; _t[key + "_who"] = w.m.geom(who).name or w.m.body(w.m.geom_bodyid[who]).name
    mo.srv.hooks.append(hook)
    out = hop(w, L, mo, name, inward(sq), "out", track)
    back = hop(w, L, mo, name, sq, "back", track) if out["ok"] else None
    mo.srv.hooks.remove(hook)
    reach = round(float(np.linalg.norm(np.asarray(L.square_xy(sq), float) - np.asarray(w.kins[0].pan_xy)) * 1000))
    print("CC", json.dumps(dict(commit=commit, board=bi, dx_mm=DXM, dy_mm=DYM, chain_loop_mm=os.environ.get("CHAIN_LOOP_MM"), wrist=os.environ.get("WRIST_HOUSING") == "1", floor=os.environ.get("LIFT_FLOOR_DEG", "-55"), servo=os.environ.get("IK_SERVO", "default"), sq=sq, reach_mm=reach,
                          out=out, back=back, passed=bool(out["ok"] and back and back["ok"]),
                          min_clear_loop_mm=(None if track["loop"] > 1e8 else round(track["loop"] * 1000, 1)), loop_arm_geom=track["loop_who"],
                          min_clear_bracket_mm=(None if track["brk"] > 1e8 else round(track["brk"] * 1000, 1)), bracket_arm_geom=track["brk_who"],
                          mast=os.environ.get("MAST") == "1", min_clear_mast_mm=(None if track["mast"] > 1e8 else round(track["mast"] * 1000, 1)), mast_arm_geom=track["mast_who"], mast_box=track["mast_box"])), flush=True)
    del w, mo; gc.collect()