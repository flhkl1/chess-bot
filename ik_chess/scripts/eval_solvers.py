"""Measure Kin.solve variants (ik_chess/solver_variants.py: fd, analytic, closed) on one move: end-to-end run per variant (wall, share of the wall spent in Kin.solve, outcome vs the fd run) and a REPLAY of every
solve call of the fd run through each variant (speed, max joint / TCP difference, acceptance changes). Measurement only: nothing changes a default (#367).
usage: eval_solvers.py CASE OUT.json [VARIANTS=analytic,analytic_stall,closed]      CASE: stock_e2e4 | long_e2e4 | rail_f6h5 | capture   (run from anywhere; imports the repo this file lives in)"""
import gc
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]
import chess  # noqa: E402
import numpy as np  # noqa: E402

import matrix_check as MC  # noqa: E402
import scorecard as SC  # noqa: E402
from ik_chess import solver_variants as SV  # noqa: E402
from ik_chess.arm import Kin  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from simtest import trace as T  # noqa: E402

case, out = sys.argv[1:3]
VARS = (sys.argv[3] if len(sys.argv) > 3 else "analytic,analytic_stall,closed").split(",")
if os.environ.get("EVAL_NO_BUDGET"):          # main's planner cuts searches by WALL-CLOCK budgets (DIRECT_BUDGET_S, CLEAR_SEARCH_BUDGET_S): switch them off to compare plans of solvers of different speed
    import ik_chess.motion as _M
    _M.CLEAR_SEARCH_BUDGET_S = 1e9
    _M.DIRECT_BUDGET_S = 1e9
if os.environ.get("IK_SOLVER"):
    raise SystemExit("unset IK_SOLVER: the variants are chosen by this script")


def build():
    if case in ("stock_e2e4", "capture", "long_e2e4"):
        arm, board = ("long", "b57") if case == "long_e2e4" else ("stock", "team27")
        L = SC.make_layout(arm, board, MC.resolve_set("measured"), SC.NEAR_GAP[(arm, board)], SC.RISER_MM.get((arm, board), 5.5) * 1e-3, "team")
        w = SimWorld(L, seed=1, arm=MC.ARMS[arm], offset_frac=0.0, knight_tidy=True)
        fen, uci = (chess.STARTING_FEN, "e2e4") if case != "capture" else ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "e4d5")
        b = chess.Board(fen)
        w.setup(b)
        w.reset_arms()
        mos = [Skills(w, k, log=None) for k in range(2)]
        for m in mos:
            m.tilts = tuple(t for t in m.tilts if abs(t) <= 15.0)
    else:
        import games
        import rail_bwood
        from real.wrist_housing import housing_geoms
        setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
        WG = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
        J = json.loads((ROOT / "hardware/simul_rail/layout_Bwood_lean.json").read_text())
        fen, uci, _ = games.position("immortal", 13)
        L, bd = rail_bwood.build(J, 2, None)
        b = chess.Board(fen)
        L = L.with_(robot_white=(bool(b.turn),), yaw_deg=(180.0 if bd["row"] == 1 else 0.0) + (180.0 if b.turn else 0.0), wrist_geoms=WG)
        Skills.RAIL_V, Skills.RAIL_A = 0.07, 0.4
        w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
        w.setup(b)
        w.reset_arms()
        mos = Skills(w, 0, log=None)
        mos.at_home = True
    return w, mos, b, uci


class Meter:
    """Wraps whatever Kin.solve currently is: counts and times the calls, optionally records them."""

    def __init__(self, w, record=False):
        self.n, self.t, self.rec, self.w, self.fails = 0, 0.0, [] if record else None, w, 0
        self.inner = Kin.solve
        meter = self

        def solve(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
            t0 = time.perf_counter()
            r = meter.inner(kin, p, yaw_j, tilt_deg, q0, iters, tol)
            meter.t += time.perf_counter() - t0
            meter.n += 1
            meter.fails += int(not (r[1] < 6e-4 and r[2] < 2.0 and abs(r[3]) < 0.07))
            if meter.rec is not None:
                meter.rec.append((w.kins.index(kin), float(kin.rail_x), np.array(p, float), float(yaw_j), float(tilt_deg), np.array(q0, float), iters, tol, (np.array(r[0]), r[1], r[2], r[3])))
            return r
        Kin.solve = solve

    def off(self):
        Kin.solve = self.inner


def summarize_logs(mos):
    mos = mos if isinstance(mos, list) else [mos]
    d = dict(grasp=[], place=[], clear=[], alts=[])
    for m in mos:
        d["grasp"] += [{k: v for k, v in g.items() if isinstance(v, (int, float, str))} for g in m.grasp_log]
        d["place"] += [{k: v for k, v in g.items() if isinstance(v, (int, float, str))} for g in m.place_log]
        d["clear"] += [list(c) for c in m.clear_log]
        d["alts"] += [dict(kind=a["kind"], piece=a["piece"], chosen=a["chosen"], nb_mm=a["nb_mm"]) for a in m.clear_alts]
    return d


def run(variant, record=False, keep_world=False):
    SV.install("fd")
    w, mos, b, uci = build()
    SV.install(variant)
    meter = Meter(w, record)
    ml = mos if isinstance(mos, list) else [mos]
    sink = []
    for m in ml:
        m.plan_sink = sink.append
    pl = Player(w, mos, "oracle")
    pl.reset(b)
    tr = T.attach(w, ml, 3, pl)
    t0 = time.perf_counter()
    try:
        r = pl.play(b, chess.Move.from_uci(uci))
        ok, why = bool(r.ok), str(getattr(r, "why", ""))
    except Exception as e:                      # a variant that breaks the plan is a finding, not a crash
        ok, why = False, f"EXCEPTION {type(e).__name__}: {e}"
    wall = time.perf_counter() - t0
    meter.off()
    a = tr.arrays()
    res = dict(variant=variant, ok=ok, why=why[:200], wall_s=round(wall, 2), solve_s=round(meter.t, 2), solve_share=round(meter.t / wall, 3), solves=meter.n, failing_solves=meter.fails, ticks=len(a["t"]), digest=tr.digest()[:16],
               min_clear_mm=round(float(np.nanmin(a["clear"])) * 1000, 3) if len(a["clear"]) else None, logs=summarize_logs(mos),
               _q=a["q_cmd"], _tcp=a["tcp"], _sink=sink)
    print(json.dumps({k: v for k, v in res.items() if not k.startswith("_") and k != "logs"}), flush=True)
    rec = meter.rec
    if keep_world:
        return res, rec, w
    del w, mos, pl, tr
    gc.collect()
    return res, rec, None


def pcts(x):
    x = np.asarray(x, float)
    return dict(n=int(len(x)), median=float(np.median(x)) if len(x) else None, p99=float(np.percentile(x, 99)) if len(x) else None, max=float(x.max()) if len(x) else None)


def accepted(r):
    return r[1] < 6e-4 and r[2] < 2.0 and abs(r[3]) < 0.07


def replay(w, rec, variant):
    SV.install(variant)
    t0 = time.perf_counter()
    outs = []
    for k, rx, p, y, t, q0, it, tol, _ in rec:
        kin = w.kins[k]
        if kin.rail is not None and kin.rail_x != rx:
            kin.set_rail(rx)
        outs.append(Kin.solve(kin, p, y, t, q0, it, tol))
    dt = time.perf_counter() - t0
    SV.install("fd")
    return outs, dt


def compare_calls(w, rec, outs):
    dq, dp, both, fd_only, var_only = [], [], 0, 0, 0
    for (k, rx, p, y, t, q0, it, tol, base), o in zip(rec, outs):
        a0, a1 = accepted(base), accepted(o)
        if a0 and a1:
            both += 1
            kin = w.kins[k]
            if kin.rail is not None and kin.rail_x != rx:
                kin.set_rail(rx)
            dq.append(float(np.abs(base[0] - o[0]).max()))
            dp.append(float(np.linalg.norm(kin.fk(base[0])[0] - kin.fk(o[0])[0])) * 1000)
        elif a0:
            fd_only += 1
        elif a1:
            var_only += 1
    return dict(calls=len(rec), variant_failing=sum(1 for o in outs if not accepted(o)), both_accepted=both, accepted_only_by_fd=fd_only, accepted_only_by_variant=var_only, joint_diff_rad=pcts(dq), tcp_diff_mm=pcts(dp))


def outcome(base, var):
    d = dict(ok_same=base["ok"] == var["ok"], ok=var["ok"], why=var["why"], ticks_base=base["ticks"], ticks_var=var["ticks"])
    if base["ticks"] == var["ticks"]:
        d["cmd_joint_diff_rad_max"] = float(np.abs(base["_q"] - var["_q"]).max())
        d["tcp_stream_diff_mm_max"] = float(np.linalg.norm(base["_tcp"] - var["_tcp"], axis=1).max() * 1000)
    ps, vs = base["_sink"], var["_sink"]
    d["trajectories_base_var"] = [len(ps), len(vs)]
    if len(ps) == len(vs) and ps:
        d["planned_polyline_diff_mm_max"] = max((float(np.abs(np.array(a["pts"]) - np.array(b["pts"])).max() * 1000) if len(a["pts"]) == len(b["pts"]) else float("inf")) for a, b in zip(ps, vs))
    d["min_clear_mm"] = [base["min_clear_mm"], var["min_clear_mm"]]
    gl0, gl1 = base["logs"], var["logs"]
    same_struct = all(len(gl0[k]) == len(gl1[k]) for k in gl0)
    d["logs_same_length"] = same_struct
    if same_struct:
        worst, flips, perfield = 0.0, 0, {}
        for k in ("grasp", "place", "clear"):
            for a, b in zip(gl0[k], gl1[k]):
                items = zip(a, b) if k == "clear" else [(f, a[f], b.get(f)) for f in a]
                for it in items:
                    f, x, y = (k, it[0], it[1]) if k == "clear" else it
                    if isinstance(x, (int, float)) and isinstance(y, (int, float)):
                        perfield[f"{k}.{f}"] = max(perfield.get(f"{k}.{f}", 0.0), abs(x - y))
                    elif x != y:
                        flips += 1
        clr = [v for f, v in perfield.items() if f.startswith("clear.") or f in ("grasp.target_margin_mm", "grasp.neighbour_mm")]
        worst = max(clr) if clr else 0.0
        d["log_field_diff_max"] = {f: round(v, 4) for f, v in perfield.items() if v > 0}
        d["clearance_log_diff_max_mm"] = worst        # grasp margin / neighbour clearance (rounded to 0.01 mm in the log) and the per-path minimum clearances
        d["log_non_numeric_changes"] = flips
        d["clearance_search_choices_same"] = [(a["kind"], a["piece"], a["chosen"]) for a in gl0["alts"]] == [(a["kind"], a["piece"], a["chosen"]) for a in gl1["alts"]]
        d["same_to_0.01mm"] = bool(worst <= 0.01 and flips == 0 and d["clearance_search_choices_same"])
    return d


res = dict(case=case)
base, rec, w = run("fd", record=True, keep_world=True)
res["fd"] = {k: v for k, v in base.items() if not k.startswith("_")}
res["replay"] = {}
for v in ["fd"] + VARS:
    outs, dt = replay(w, rec, v)
    res["replay"][v] = dict(time_s=round(dt, 2), **compare_calls(w, rec, outs))
    print("replay", v, json.dumps(res["replay"][v]), flush=True)
if True:       # the analytic Jacobian against mj_jacSite and the finite-difference one, on a few recorded states
    import mujoco
    k0 = rec[0][0]
    kin = w.kins[k0]
    errs = []
    for _, rx, p, y, t, q0, it, tol, _b in rec[:: max(1, len(rec) // 40)]:
        if kin.rail is not None:
            kin.set_rail(rx)
        q = np.clip(q0, SV.LO, SV.HI)
        rad = p[:2] - kin.pan_xy
        rad = rad / max(np.linalg.norm(rad), 1e-6)
        r0, Ja, *_ = SV.jacobian_analytic(kin, q, p, rad, y, np.deg2rad(t))
        mujoco.mj_comPos(kin.m, kin.d)
        jp, jr = np.zeros((3, kin.m.nv)), np.zeros((3, kin.m.nv))
        mujoco.mj_jacSite(kin.m, kin.d, jp, jr, kin.site)
        dofs = [int(kin.m.jnt_dofadr[j]) for j in SV._joint_ids(kin)]
        Jfd = np.empty((5, 5))
        for i in range(5):
            dq_ = q.copy(); dq_[i] += 1e-5
            Jfd[:, i] = (SV.jacobian_analytic(kin, dq_, p, rad, y, np.deg2rad(t))[0] - r0) / 1e-5
        errs.append((float(np.abs(Ja[:3] - jp[:, dofs] * 1000).max()), float(np.abs(Ja - Jfd).max())))
    e = np.array(errs)
    res["jacobian_check"] = dict(states=len(e), analytic_vs_mj_jacSite_pos_max=float(e[:, 0].max()), analytic_vs_forward_difference_max=float(e[:, 1].max()), units="rows scaled by 1000 (mm), 60, 12 as in the residual")
print(json.dumps(res["jacobian_check"]), flush=True)
del w
gc.collect()
res["variants"] = {}
for v in VARS:
    var, _, _ = run(v)
    res["variants"][v] = dict({k: x for k, x in var.items() if not k.startswith("_") and k != "logs"}, outcome=outcome(base, var))
    print("outcome", v, json.dumps(res["variants"][v]["outcome"]), flush=True)
json.dump(res, open(out, "w"), indent=1, default=str)
