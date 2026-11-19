"""Do the planner's grasp and castling DECISIONS made from a measured scene_profile.json match those made from the true piece set?
Plan-only (no execution): for the black arm (robot 0) of the set's matching board:
  * castling: the rook next to the king after the king has castled (O-O: rook h8 with the king on g8, O-O-O: rook a8 with the king on c8):
    the rook-grip ladder of player._relocate_low on plan_descent with the lean search;
  * start-position grasps of K Q R B N P.
Each is planned in a world built from the TRUE set (truth) and in a world built from the ESTIMATED profile (est). The estimated plan's joint path
is then checked against the TRUE geometry (the clearance it really has): 'danger' = the estimated model says feasible but the true clearance is
below MIN_CLEAR; 'false alarm' = the estimated model says infeasible although the true set is feasible.
python metrology_decision.py OUT.json SET SCENE_PROFILE.json [--k 2.0]"""
import json
import sys
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src" / "robot"))
from ik_chess import piece_sets as PS                                # noqa: E402
from ik_chess.geometry import register_piece_set                     # noqa: E402
from ik_chess.motion import MIN_CLEAR, Skills                        # noqa: E402
from ik_chess.player import Player                                   # noqa: E402
from ik_chess.world import SimWorld                                  # noqa: E402
from scene_metrology import profile as PR                            # noqa: E402

FEN = "r3k2r/pppqbppp/2n1bn2/3pp3/3PP3/2N1BN2/PPPQBPPP/R3K2R b KQkq - 0 1"
SEED_Q = np.array([0.0, 0.2, 0.6, 1.0, 0.0])
LADDER = ((-0.016, 0.0006), (-0.011, 0.0006), (-0.006, 0.0006), (0.0, 0.0006), (-0.016, 0.0004), (-0.011, 0.0004))


JAW = {}      # --jaw-upper: the scene profile (floors, bias, king floor; NOT inflated) the jaw opening is taken from


def set_jaw(mo, name):
    """Contract of the jaw opening: gap >= 2 * (widest upper-bound radius from the grip height up + margin), whatever the radius AT the grip height says."""
    if not JAW:
        return
    typ, gh, rg, _ = mo.spec(name)
    letter = {'king': 'K', 'queen': 'Q', 'rook': 'R', 'bishop': 'B', 'knight': 'N', 'pawn': 'P'}[typ]
    j = PR.jaw_opening(JAW['prof'], letter, gh, k=JAW['k'], margin_mm=JAW['margin'])
    if JAW.get('standoff'):
        return                                          # the stand-off AND the opening both come from the upper bound (spec() is wrapped in make_world)
    mo.open_extra = max(JAW['open_extra'], j['gap_open_m'] - 2 * rg)


def make_world(L):
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.0)           # pieces exactly on the square centres: both worlds then hold identical positions (scatter's rejection sampling consumes the RNG stream by piece size)
    w.reset_arms()
    mos = [Skills(w, k) for k in range(2)]
    if JAW.get('standoff'):
        for mo in mos:
            def spec(n, _o=mo.spec):
                typ, gh, rg, hh = _o(n)
                letter = {'king': 'K', 'queen': 'Q', 'rook': 'R', 'bishop': 'B', 'knight': 'N', 'pawn': 'P'}[typ]
                j = PR.jaw_opening(JAW['prof'], letter, gh, k=JAW['k'], margin_mm=JAW['margin'])
                return typ, gh, max(rg, j['descent_radius_upper_m'] + JAW['margin'] * 1e-3), hh
            mo.spec = spec
    p = Player(w, mos, "oracle")
    return w, mos, p


def castle_setup(w, p, king_to):
    b = chess.Board(FEN)
    p.reset(b)
    kn = p.sq2name["e8"]
    w.put(kn, w.L.square_xy(king_to), 0.0)
    import mujoco
    mujoco.mj_forward(w.m, w.d)
    return kn


def plan_rook(mo, p, w, rook_sq, sc):
    nm = p.sq2name[rook_sq]
    set_jaw(mo, nm)
    for bias, mc in LADDER:
        mo.gh_bias, mo.lean_search, mo.min_clear = bias * sc, True, mc
        plan = mo.plan_descent(nm, w.pos(nm)[:2], SEED_Q, mo.z_top)
        if plan is not None and not plan.get("blocked"):
            break
        plan = None
    mo.gh_bias, mo.lean_search, mo.min_clear = 0.0, False, MIN_CLEAR
    mo.open_extra = JAW.get('open_extra', mo.open_extra)
    return plan


def plan_start(mo, p, w, sq):
    nm = p.sq2name[sq]
    set_jaw(mo, nm)
    for bump in (0.0, 0.003, 0.006):
        mo.gh_bump = bump * max(1.0, w.L.piece_scale)
        plan = mo.plan_descent(nm, w.pos(nm)[:2], SEED_Q, mo.z_top)
        if plan is not None and not plan.get("blocked"):
            break
        plan = None
    mo.gh_bump = 0.0
    mo.open_extra = JAW.get('open_extra', mo.open_extra)
    return plan


def true_clear(mo_true, plan):
    if plan is None:
        return None
    return float(mo_true.check(mo_true.with_g(plan["qs"], plan["g_open"])))


def split_clear(mo, w, plan, target):
    """Minimum clearance along the plan's joint path, split by what it is to: `target` = the grasped piece alone (open-jaw-to-target margin, which
    the planner's check(ignore=()) includes), `neigh` = everything else (the neighbouring pieces, the board). `body` names the limiting body of each."""
    if plan is None:
        return None
    qs = mo.with_g(plan["qs"], plan["g_open"])
    others = tuple(n for n in w.names if n != target)
    best = {"full": (1.0, None), "target": (1.0, None), "neigh": (1.0, None)}
    for q in mo.densify(qs):
        for key, ign in (("full", ()), ("neigh", (target,)), ("target", others)):
            d, who = mo.cl.min_dist(q, None, None, ign, detail=True)
            if d < best[key][0]:
                best[key] = (d, None if who is None else f"{who[2]}|{who[3]}")
    return {k: dict(mm=1e3 * v[0], body=v[1]) for k, v in best.items()}


CASES = {"B_O-O": ("g8", "h8"), "B_O-O-O": ("c8", "a8")}
STARTS = ("e8", "d8", "a8", "c8", "b8", "e7")


def plans_for(L, p_name, est_plans=None, mo_true_world=None):
    """Plan every decision case in a world built on layout L -> {case: plan or None}. If `est_plans` is given (this is the TRUE world), each
    case also records the clearance the ESTIMATED plan's joint path really has in THIS world, checked in the same scene state the plan was made for."""
    w, mos, p = make_world(L)
    sc = max(1.0, L.piece_scale)
    out, true, split_t, split_e = {}, {}, {}, {}
    for key, (king_to, rook_sq) in CASES.items():
        castle_setup(w, p, king_to)
        out[key] = plan_rook(mos[0], p, w, rook_sq, sc)
        if est_plans is not None:
            true[key] = None if est_plans[key] is None else true_clear(mos[0], est_plans[key])
            split_e[key] = split_clear(mos[0], w, est_plans[key], p.sq2name[rook_sq])
            split_t[key] = split_clear(mos[0], w, out[key], p.sq2name[rook_sq])
        print(p_name, key, None if out[key] is None else round(out[key]["clear"] * 1e3, 2), flush=True)
    p.reset(chess.Board())
    for sq in STARTS:
        out["grasp_" + sq] = plan_start(mos[0], p, w, sq)
        if est_plans is not None:
            true["grasp_" + sq] = None if est_plans["grasp_" + sq] is None else true_clear(mos[0], est_plans["grasp_" + sq])
            split_e["grasp_" + sq] = split_clear(mos[0], w, est_plans["grasp_" + sq], p.sq2name[sq])
            split_t["grasp_" + sq] = split_clear(mos[0], w, out["grasp_" + sq], p.sq2name[sq])
        print(p_name, sq, None if out["grasp_" + sq] is None else round(out["grasp_" + sq]["clear"] * 1e3, 2), flush=True)
    return out, (true, split_t, split_e) if est_plans is not None else true


def main():
    """Two phases so that each process holds ONE world (the machine is shared; a world is ~1.5 GB):
    --phase est : plan in the world built from the estimated profile, save the plans (pickle);
    --phase gt  : plan in the world built from the TRUE set, load the estimated plans and check their joint paths against the true geometry."""
    import pickle
    out = Path(sys.argv[1])
    name = sys.argv[2]
    prof = json.load(open(sys.argv[3]))
    phase = sys.argv[sys.argv.index("--phase") + 1] if "--phase" in sys.argv else "both"
    k = float(sys.argv[sys.argv.index("--k") + 1]) if "--k" in sys.argv else 2.0
    prof = PR.apply_floors(PR.knight_envelope(prof))
    if "--bias" in sys.argv:
        prof = PR.apply_bias(prof, json.load(open(sys.argv[sys.argv.index("--bias") + 1])))
    prof = PR.king_floor(prof)
    if "--jaw-upper" in sys.argv and phase in ("est", "both"):          # est world only: the true world plans with the true set's own opening
        from ik_chess.motion import OPEN_EXTRA
        JAW.update(prof=prof, k=k, margin=float(sys.argv[sys.argv.index("--jaw-upper") + 1]), open_extra=OPEN_EXTRA, standoff="--standoff" in sys.argv)
    border = prof["board"]["border"] if prof["board"]["border"] is not None else 0.025
    L_gt = PS.layout_for_set(name, "long", border=border)
    profiles, kh = PR.to_piece_set(PR.inflate(prof, k) if k else prof, native_scale=L_gt.piece_scale)
    ename = f"est_{name}_k{k:g}"
    register_piece_set(ename, profiles, kh)
    L_est = L_gt.with_(piece_set=ename)                  # same piece_scale as the true set: ladders and transport heights scale alike
    pk = out.with_suffix(".est_plans.pkl")
    if phase in ("est", "both"):
        ple, _ = plans_for(L_est, "est")
        pickle.dump(dict(plans=ple, king_h_est_mm=kh * 1e3), open(pk, "wb"))
        if phase == "est":
            return
    est = pickle.load(open(pk, "rb"))
    ple = est["plans"]
    plg, (tcl, spt, spe) = plans_for(L_gt, "truth", est_plans=ple)
    res = dict(set=name, k=k, king_h_est_mm=est["king_h_est_mm"], king_h_true_mm=PS.SPECS[name]["pieces"]["K"]["h"], cases={})
    for key in plg:
        a, b = plg[key], ple[key]
        res["cases"][key] = dict(truth_ok=a is not None, truth_clear_mm=None if a is None else a["clear"] * 1e3,
                                 est_ok=b is not None, est_clear_mm=None if b is None else b["clear"] * 1e3,
                                 est_plan_true_clear_mm=None if tcl[key] is None else tcl[key] * 1e3,
                                 truth_plan_split=spt[key], est_plan_split=spe[key])
    for c in res["cases"].values():
        c["danger"] = bool(c["est_ok"] and c["est_plan_true_clear_mm"] is not None and c["est_plan_true_clear_mm"] < 0.0)                  # penetration of the true geometry
        c["below_tier"] = bool(c["est_ok"] and c["est_plan_true_clear_mm"] is not None and c["est_plan_true_clear_mm"] < 0.4)   # under the lowest clearance tier (0.4 mm) the rook ladder accepts
        c["false_alarm"] = bool((not c["est_ok"]) and c["truth_ok"])
        c["agree"] = bool(c["est_ok"] == c["truth_ok"] and not c["danger"])
    json.dump(res, open(out, "w"), indent=1, default=float)
    print(json.dumps({k_: (v["agree"], v["danger"]) for k_, v in res["cases"].items()}))


if __name__ == "__main__":
    main()
