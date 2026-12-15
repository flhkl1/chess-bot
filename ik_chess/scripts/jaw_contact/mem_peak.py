"""Peak MuJoCo memory use in the largest worlds with the STIFF pad contact (#364): maxuse_arena / maxuse_stack (bytes), maxuse_con, maxuse_efc, after construction and after one pawn hop. Run with IK_MJ_MEMORY=3e8 so nothing overflows
and IK_JAW_SOLIMP set to the stiff solimp. Worlds: band.py's (two long arms, full start position, scatter 0.10) for two piece sets, the stock arm on team27 (measured set, scorecard layout), and, with REACH=1, the rail layout of PR #315."""
import sys, os, json, importlib.util as u
from pathlib import Path
import numpy as np, chess, mujoco
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "ik_chess/scripts"))
from ik_chess.motion import Skills, Fail
from ik_chess.world import SimWorld
out = []

def peak(label, w, hop=("e2", "e4"), k=None):
    d, m = w.d, w.m
    r = dict(world=label, ncon_max=int(d.maxuse_con), nefc_max=int(d.maxuse_efc), arena_B=int(d.maxuse_arena), stack_B=int(d.maxuse_stack), narena_B=int(m.narena))
    try:
        k = 0 if k is None else k
        mo = Skills(w, k, log=None)
        pawn = next((n for n, v in w.where.items() if v == ("sq", hop[0]) and "P" in n), None)
        if pawn:
            mo.pick(pawn, np.asarray(w.pos(pawn)[:2], float)); mo.place(np.asarray(w.L.square_xy(hop[1]), float), where=("sq", hop[1])); mo.go_home()
    except Fail as e:
        r["hop_fail"] = str(e)[:60]
    r.update(after_hop=dict(ncon_max=int(d.maxuse_con), nefc_max=int(d.maxuse_efc), arena_B=int(d.maxuse_arena), stack_B=int(d.maxuse_stack)))
    out.append(r); print("MP", json.dumps(r), flush=True)

ONLY = os.environ.get("ONLY_REACH") == "1"
sp = u.spec_from_file_location("band", ROOT / "ik_chess/simtest/band.py")
sys.path.insert(0, str(ROOT / "ik_chess/simtest"))
band = u.module_from_spec(sp); sp.loader.exec_module(band)
for pset in (() if ONLY else ("polyhaven_staunton", "kripner")):
    try:
        w = band.build_world(pset); peak("band.py long " + pset, w, k=w.L.robot_of_color(True))
    except Exception as e:
        print("MP", json.dumps(dict(world="band.py " + pset, error=str(e)[:150])), flush=True)
if not ONLY:
  spc = u.spec_from_file_location("sc", ROOT / "ik_chess/scripts/scorecard.py"); sc = u.module_from_spec(spc); sys.modules["sc"] = sc; spc.loader.exec_module(sc)
  L = sc.make_layout("stock", "team27", sc.MC.resolve_set("measured"), sc.NEAR_GAP[("stock", "team27")], sc.RISER_MM.get(("stock", "team27"), 5.5) * 1e-3, sc.default_wrist("stock"))
  w = SimWorld(L, seed=1, arm=sc.MC.ARMS["stock"], offset_frac=0.10, knight_tidy=True); w.setup(chess.Board()); w.reset_arms()
  peak("stock team27 measured, scorecard", w, k=L.robot_of_color(True))
  L = sc.make_layout("long", "b57", sc.MC.resolve_set("measured"), sc.NEAR_GAP[("long", "b57")], sc.RISER_MM.get(("long", "b57"), 5.5) * 1e-3, sc.default_wrist("long"))
  w = SimWorld(L, seed=1, arm=sc.MC.ARMS["long"], offset_frac=0.10, knight_tidy=True); w.setup(chess.Board()); w.reset_arms()
  peak("long b57 measured, scorecard", w, k=L.robot_of_color(True))
if os.environ.get("REACH") == "1":
    spr = u.spec_from_file_location("rbw", ROOT / "ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(spr); spr.loader.exec_module(R)
    L, bd = R.rb.build(R.J, 5)
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0); b = chess.Board(); w.setup(b); w.reset_arms(); w.set_rail(0, -0.170)
    peak("rail layout board 5 (#315)", w, k=0)
