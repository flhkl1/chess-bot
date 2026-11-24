"""Sim validation on the team's measured rig (branch nov21: STOCK SO-101, 27.25 mm squares, 2.1 mm hinge gap between ranks 4 and 5, 2.7 deg tilt, piece_profiles.json, parking home_q_deg),
jaw mu from IK_JAW_MU (default 0.3). Dry-run plans only (the real runner's Session in DRY mode: no hardware is ever opened).
  python nov21_validate.py --suite moves|game|grasps [--mode clean|refined|raw] [--seed N] [--max N] [--pgn P]
Modes (camera-to-arm calibration is ~4-5 mm): clean = pieces at the nominal square centres; refined = pieces 4.5 mm off, the wrist look returns the truth + 1 mm noise;
raw = pieces 4.5 mm off and NO wrist correction (the planner aims at the nominal centre: the pessimistic bound).
Reports, per planned move: ok / why, min clearance and every sample under the gate, grasp neighbour clearance and target margin, touches / knocks, duration, safety-layer verdict."""
import argparse, json, sys
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
from real.config import Config  # noqa: E402
from real.session import DRY, Session  # noqa: E402
from real.boardlayout import load_model  # noqa: E402
from real.safety import validate_trajectory  # noqa: E402

RUNG0 = [  # (name, fen, uci): the robot plays Black (rank 8 nearest the arm)
    ("a-pawn", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "a7a5"),
    ("d-pawn two", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "d7d5"),
    ("h-pawn two", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "h7h5"),
    ("e-pawn", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "e7e5"),
    ("pawn across the hinge", "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2", "d5d4"),
    ("knight b8", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "b8c6"),
    ("knight g8", "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "g8f6"),
    ("bishop f8", "rnbqkbnr/pppp1ppp/8/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 2", "f8c5"),
    ("queen d8", "rnbqkbnr/pppp1ppp/8/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 2", "d8f6"),
    ("king e8", "rnbqkbnr/pppp1ppp/8/4p3/4P3/5N2/PPPP1PPP/RNBQKB1R b KQkq - 1 2", "e8e7"),
    ("rook a8", "r3k2r/8/8/8/8/8/8/R3K2R b KQkq - 0 1", "a8a5"),
    ("rook h8", "r3k2r/8/8/8/8/8/8/R3K2R b KQkq - 0 1", "h8h5"),
    ("O-O", "r3k2r/8/8/8/8/8/8/R3K2R b KQkq - 0 1", "e8g8"),
    ("O-O-O", "r3k2r/8/8/8/8/8/8/R3K2R b KQkq - 0 1", "e8c8"),
    ("capture to tray", "rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2", "d8d5"),
    ("en passant", "rnbqkbnr/ppp1pppp/8/8/3pP3/8/PPPP1PPP/RNBQKBNR b KQkq e3 0 2", "d4e3"),
    ("promotion", "8/8/8/8/8/8/p6k/4K3 b - - 0 1", "a2a1q"),
]


ZERR_MM = 0.0


def build(mode, seed, config, board_tilt="model", tilt_extra_deg=0.0, predicted=False):
    cfg = Config.load(config)
    cfg.predicted_clearance = predicted
    cfg.setup = dict(cfg.setup)
    cfg.setup["board_tilt"] = board_tilt
    cfg.setup["tilt_extra_deg"] = tilt_extra_deg
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.board_model = str(ROOT / "calib" / "board_model.json")
    bm = load_model(cfg.board_model)
    s = Session(cfg, bm, DRY, out=lambda *a, **k: None)
    rng = np.random.default_rng(seed)
    tw = s.twin
    if ZERR_MM:
        import mujoco

        def bias(q6, k=tw.kin):
            """Joint offsets that put the executed tip ZERR_MM lower than commanded (a pose-height error: the real arm's residual sag), by the Jacobian pseudo-inverse of the tip's z."""
            for a_, v in zip(k.qa, q6[:5]):
                k.d.qpos[a_] = v
            mujoco.mj_kinematics(k.m, k.d)
            mujoco.mj_comPos(k.m, k.d)
            jp = np.zeros((3, k.m.nv))
            mujoco.mj_jacSite(k.m, k.d, jp, None, k.site)
            dofs = [int(k.m.jnt_dofadr[int(np.flatnonzero(k.m.jnt_qposadr == a_)[0])]) for a_ in k.qa[:5]]
            J = jp[:, dofs]
            return np.linalg.pinv(J) @ np.array([0.0, 0.0, -ZERR_MM / 1000.0])
        tw.srv.ctrl_bias_fn = bias
    if mode == "raw":
        tw.mo.refiner = tw.player.refiner = (lambda player, name, c: np.asarray(c, float))
    elif mode == "refined":
        def ref(player, name, c):
            sq = tw.L.square_of_xy(c)
            return np.asarray(tw._offsets.get(sq, c), float) + rng.normal(0, 0.001 / np.sqrt(2), 2)
        tw.mo.refiner = tw.player.refiner = ref
    return cfg, bm, s, rng


def offsets_for(mode, board, tw, rng, sigma=0.0045):
    if mode == "clean":
        return None
    off = {}
    for sq, pc in board.piece_map().items():
        name = chess.square_name(sq)
        c = np.asarray(tw.L.square_xy(name), float)
        d = rng.normal(0, sigma / np.sqrt(2), 2)
        off[name] = c + d
    return off


def breakdown(tw, board, mv, plan, q0, stride=5):
    """Planned clearance split by what the arm is near (mm, min over the stream): neighbour pieces, board, table, wrist housing (the grasped piece is ignored here; its pad margin is reported separately)."""
    tw._begin(q0, board)
    mover = tw.player.sq2name.get(chess.square_name(mv.from_square))
    victim = tw.player.sq2name.get(chess.square_name(mv.to_square))
    extra = []
    if board.is_en_passant(mv):                                  # the captured pawn is not on the target square
        extra.append(tw.player.sq2name.get(chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))))
    if board.is_castling(mv):                                    # the rook is a second mover
        rk = chess.square(7 if chess.square_file(mv.to_square) == 6 else 0, chess.square_rank(mv.from_square))
        extra.append(tw.player.sq2name.get(chess.square_name(rk)))
    out = {"neighbour": 1e3, "board": 1e3, "table": 1e3, "housing": 1e3, "other": 1e3}
    pieces = set(tw.w.names)
    for q in np.asarray(plan.traj)[::stride]:
        d, who = tw.mo.cl.min_dist(q, ignore=tuple(x for x in (mover, victim, *extra) if x), detail=True)
        if who is None:
            continue
        g1, g2, b1, b2 = who
        k = "table" if g1 == "floor" else "housing" if ("wristhw" in g1 or "wristhw" in g2) else "neighbour" if (b1 in pieces or b2 in pieces) else "board" if ("board" in g1 + g2 or "slab" in g1 + g2) else "other"
        if 1000.0 * d < out[k]:
            out[k] = 1000.0 * d
            if k == "other":
                out["other_pair"] = f"{g1}|{g2}|{b1}|{b2}"

    return {k: (v if isinstance(v, str) else None if v >= 1e3 else round(v, 2)) for k, v in out.items()}


from real.release import release_windows  # noqa: E402


def release_check(tw, plan, mover, flag_mm=3.0):
    """Through each retreat after a release: the PREDICTED real arm (planned joints + the direction-dependent servo lag, real/servo_model.predicted_measured) against the piece that was just placed, mm; planned for comparison.
    Also the TCP height change after the release (planned): it must not go down."""
    import mujoco
    from real.servo_model import predicted_measured
    cl = tw.mo.cl
    if mover not in cl.piece_g:
        return {}
    traj = np.asarray(plan.traj, float)
    pred = predicted_measured(traj, plan.dt, tw.sag.gravity_torque)
    rb = cl.rb
    out = []
    for i0, i1 in release_windows(tw, plan):
        z_all = np.array([tw.kin.fk(q[:5])[0][2] for q in traj[i0:i1 + 1]])
        lift = next((k for k in range(len(z_all)) if z_all[k] > z_all[0] + 0.001), 0)       # the retreat proper starts when the TCP has risen 1 mm: before it the pads still touch the piece (opening, slide)
        i0_ = i0 + lift
        res = {"lift_starts_tick": i0_}
        for nm, tr in (("planned", traj), ("predicted", pred)):
            best = 1.0
            for q in tr[i0_:i1 + 1:2]:
                cl.pd.qpos[:] = tw.w.d.qpos
                for a_, v in zip(rb["qadr"], q):
                    cl.pd.qpos[a_] = v
                mujoco.mj_kinematics(cl.pm, cl.pd)
                for ga in cl.arm_g:
                    for gp in cl.piece_g[mover]:
                        d_ = mujoco.mj_geomDistance(cl.pm, cl.pd, int(ga), int(gp), 0.05, None)
                        best = min(best, d_)
            res[nm] = round(1000.0 * best, 2)
        z = np.array([tw.kin.fk(q[:5])[0][2] for q in traj[i0:i1 + 1]])
        res["tcp_dip_after_release_mm"] = round(1000.0 * max(0.0, z[0] - z.min()), 2)
        res["flag"] = res["predicted"] < flag_mm
        res["window"] = (i0, i1)
        out.append(res)
    return {"release": out}


def row_of(label, plan, s):
    res = plan.result
    r = dict(case=label, ok=bool(plan.ok), why=plan.why, plan_s=round(plan.plan_s, 1), dur_s=round(plan.duration_s, 1))
    if plan.ok and len(plan.traj):
        try:
            from real.safety import retime
            plan2, scale = retime(plan, s.base_lim, 1.0)                  # as the session does: per-joint speed caps slow the plan, over-fine steps are subdivided
            r["retime_scale"] = round(float(scale), 3)
            plan_t, rep_t = s.timed(plan)                           # the one timing law (real/timing.py), per segment under the real limits
            r["dur_uniform_s"], r["dur_topp_s"] = round(float(plan2.duration_s / max(scale, 1e-3)), 1), round(float(plan_t.duration_s), 1)
            r["slow_dur_s"] = round(plan2.duration_s / max(scale, 1e-3), 1)
            bad = validate_trajectory(plan2.traj, plan2.dt, s.base_lim, s.twin.tcp_of, scale, start_q=s._sim_q)
            r["safety"] = "pass" if not bad else "REJECT: " + "; ".join(bad)[:160]
        except Exception as e:
            r["safety"] = f"ERROR: {str(e)[:100]}"
    if plan.ok and len(plan.traj):
        from ik_chess.arm import band_violation
        lo, hi = s.twin.srv.strict_range                       # the model range, the wrist narrowed by the stop margin
        tr = np.asarray(plan.traj)[:, :5]
        mid = tr[int(0.02 * len(tr)):int(0.98 * len(tr)) + 1]                              # ignore the parking start / end
        wm = np.degrees(np.minimum(hi[3] - mid[:, 3], mid[:, 3] - lo[3])).min() + np.degrees(0.0)
        stop_hi = float(np.degrees(s.twin.jhi[3]))
        r["wrist_margin_to_stop_deg"] = round(float(np.degrees(s.twin.jhi[3] - mid[:, 3].max())), 1)       # nearest approach to the wrist's upper stop over the move (>= wrist_stop_margin_deg wanted)
        r["wrist_margin_at_grasp_deg"] = [round(float(np.degrees(s.twin.jhi[3] - tr[i, 3])), 1) for i, _, _ in plan.checkpoints]
        r["roll_travel_deg"] = round(float(np.degrees(np.abs(np.diff(tr[:, 4])).sum())), 0)          # heading continuity: total wrist-roll swing over the move
        r["band_violation_rad"] = round(band_violation(tr, lo, hi), 3)
        r["max_tilt_deg"] = None if res is None else round(float(np.degrees(res.max_tilt)), 1) if hasattr(res, "max_tilt") and res.max_tilt == res.max_tilt else None
    cp = getattr(plan, "clear_pred_m", None)
    if cp is not None and np.isfinite(cp).any():
        cm_ = np.asarray(plan.clear_m, float)
        both = np.isfinite(cp) & np.isfinite(cm_)
        r["pred_min_clear_mm"] = round(float(1000 * np.nanmin(cp)), 2)
        r["commanded_min_clear_mm"] = round(float(1000 * np.nanmin(cm_)), 2)
        r["pred_below_3mm_ticks"] = int(((1000 * cp < 3.0) & both).sum())
        r["pred_worse_than_commanded_by_3mm_ticks"] = int(((1000 * (cm_ - cp) > 3.0) & both).sum())
    if res is not None:
        r.update(min_clear_mm=None if res.min_clear_mm != res.min_clear_mm else round(float(res.min_clear_mm), 2),
                 under_gate=[(k, v) for k, v in (res.clear_violations or [])], touches={k: v for k, v in res.touches.items() if v > 0}, drag=dict(res.drag),
                 knocked=list(res.knocked), err_mm=None if res.err_mm != res.err_mm else round(float(res.err_mm), 1),
                 grasp_nb_mm=[g.get("neighbour_mm") for g in res.grasps], grasp_margin_mm=[g.get("target_margin_mm") for g in res.grasps],
                 retries=getattr(res, "retries", None), nontarget_mm=round(float(res.nontarget_max_disp_mm), 3))
    return r


def suite_moves(a, s, rng, tw):
    rows = []
    for label, fen, uci in RUNG0:
        board = chess.Board(fen)
        mv = chess.Move.from_uci(uci)
        plan = tw.plan_move(board, mv, s._sim_q.copy(), offsets_for(a.mode, board, tw, rng))
        rows.append(row_of(label, plan, s))
        if plan.ok:
            rows[-1]["clear_breakdown_mm"] = breakdown(tw, board, mv, plan, s._sim_q.copy())
            try:
                tw._begin(s._sim_q.copy(), board)
                mover = tw.player.sq2name.get(chess.square_name(mv.from_square))
                tw.plan_move(board, mv, s._sim_q.copy(), None)         # re-plan to leave the world at its END state (the placed piece where it landed)
                rows[-1].update(release_check(tw, plan, mover))
            except Exception as e:
                rows[-1]["release_check_error"] = str(e)[:80]
    return rows


def suite_game(a, s, rng, tw):
    import chess.pgn
    g = chess.pgn.read_game(open(a.pgn))
    board, rows, n = g.board(), [], 0
    for mv in g.mainline_moves():
        if board.turn == chess.BLACK:                       # the robot plays Black
            plan = tw.plan_move(board, mv, s._sim_q.copy(), offsets_for(a.mode, board, tw, rng))
            rows.append(row_of(f"ply {board.ply() + 1} {board.san(mv)}", plan, s))
            if plan.ok:
                rows[-1]["clear_breakdown_mm"] = breakdown(tw, board, mv, plan, s._sim_q.copy())
            n += 1
            if n >= a.max:
                break
        board.push(mv)
    return rows


def suite_grasps(a, s, rng, tw):
    """Stock jaws against neighbours on every square: plan the descent for every piece of the full start position (both colours) at its square centre."""
    from ik_chess.motion import Fail
    board = chess.Board()
    tw._offsets = {}
    tw._begin(s._sim_q.copy(), board)
    rows = []
    for sq, name in sorted(tw.player.sq2name.items()):
        c = np.asarray(tw.L.square_xy(sq), float)
        try:
            tw.mo.at_home = False
            seed = tw.mo.ready_pose()[:5]
            plan = tw.mo.plan_descent(name, c, seed, tw.mo.z_top)
        except Exception as e:
            rows.append(dict(case=f"{sq} {name}", ok=False, why=f"{type(e).__name__}: {e}"))
            continue
        if plan is None:
            rows.append(dict(case=f"{sq} {name}", ok=False, why="no IK-feasible grasp"))
        else:
            rows.append(dict(case=f"{sq} {name}", ok=not plan.get("blocked"), blocked=bool(plan.get("blocked")), clear_mm=round(plan["clear"] * 1000, 2),
                             nb_mm=round(min(plan.get("nb", 1.0), 1.0) * 1000, 2), yaw=round(float(np.degrees(plan["yaw"]))), tilt=plan["tilt"], rg_mm=round(plan["rg"] * 1000, 1)))
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--suite", default="moves")
    ap.add_argument("--mode", default="clean")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max", type=int, default=30)
    ap.add_argument("--predicted", action="store_true", help="also check clearance on the servo-model-predicted path (droop + lag)")
    ap.add_argument("--board_tilt", default="model", help="model: the tilted board plane of board_model.json; flat: the flat baseline")
    ap.add_argument("--tilt_extra_deg", type=float, default=0.0, help="the TRUE board tilt differs from the model by this much about the x axis (+-3 deg: the tilt is not well pinned down)")
    ap.add_argument("--zerr_mm", type=float, default=0.0, help="executed tip this many mm LOWER than commanded (negative = higher): the residual of the sag pre-compensation")
    ap.add_argument("--config", default=str(ROOT / "calib" / "ik_real.json"))
    ap.add_argument("--pgn", default=str(ROOT / "ik_chess" / "games" / "alphazero_stockfish8_2017_immortal_zugzwang.pgn"))
    a = ap.parse_args()
    ZERR_MM = a.zerr_mm
    cfg, bm, s, rng = build(a.mode, a.seed, a.config, a.board_tilt, a.tilt_extra_deg, a.predicted)
    rows = {"moves": suite_moves, "game": suite_game, "grasps": suite_grasps}[a.suite](a, s, rng, s.twin)
    for r in rows:
        print("ROW", json.dumps(r, default=str), flush=True)
    bad = [r for r in rows if not r["ok"]]
    print(f"SUMMARY suite={a.suite} mode={a.mode} seed={a.seed}: {len(rows)} cases, {len(bad)} failed: {[r['case'] for r in bad]}")
