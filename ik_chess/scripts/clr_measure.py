"""Planner-independent clearance measurement of one planned move on the twin (used by replan_games.py and probe_clearance.py).

measure(tw, plan, b0, mv) checks EVERY tick of plan.traj (the q_cmd stream the servos get) against the position before the move:
  nontarget_*  closest approach of any ARM geom to a piece that is not part of the move (excluded: the moved piece, the captured
               piece, the castling rook, the en passant victim), with the piece, arm geom, body and phase of that tick;
  target_nonpad_* the moved piece against arm geoms that are NOT jaw pads (the pads, condim 6 in scene._tweak_arm, are the intended
               grasp contact: the fixed pad is a geom of the gripper body);
  housing_*    the measured wrist-camera housing (wristmount_*) against the arm's own links and the board;
  roll, per-phase minima, per arm part minima. Distances are signed, mm, capped at 50."""
import chess
import mujoco
import numpy as np

CAP = 0.05


def measure(tw, plan, b0, mv):
    w = tw.w; m = w.m; rb = w.meta["robots"][0]
    tr = np.asarray(plan.traj)
    tw._begin(tw.ready_q(), b0)                       # every piece back where it stands before the move
    try:
        from real.phases import plan_phases
        phases = list(plan_phases(plan, lambda q5: float(tw.tcp_of(q5)[2])))
    except Exception:
        phases = ["?"] * len(tr)
    shoulder = int(rb["shoulder"]); base = int(m.body_parentid[shoulder])

    def under(b, root):
        while b > 0:
            if b == root:
                return True
            b = int(m.body_parentid[b])
        return False
    arm = [g for g in range(m.ngeom) if (under(int(m.geom_bodyid[g]), shoulder) or int(m.geom_bodyid[g]) == base) and m.geom(g).name != "floor"]
    gname = lambda g: (m.geom(g).name or f"geom{g}") + "@" + (m.body(m.geom_bodyid[g]).name or "")
    pad = lambda g: int(m.geom_condim[g]) == 6
    mount = [g for g in arm if "wristmount_" in m.geom(g).name]
    roll_b = int(m.body_parentid[rb["gbody"]]); parent_b = int(m.body_parentid[roll_b])
    prox_b = set(); b = int(m.body_parentid[parent_b])
    while b > 0:
        prox_b.add(b); b = int(m.body_parentid[b])
    prox = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in prox_b and int(m.geom_bodyid[g]) != parent_b and m.geom(g).name != "floor"]
    slab = [g for g in range(m.ngeom) if m.geom(g).name == "board_slab"]
    tgt_sq = {mv.from_square, mv.to_square}
    if b0.is_castling(mv):
        r = chess.square_rank(mv.to_square); ks = chess.square_file(mv.to_square) == 6
        tgt_sq |= {chess.square(7 if ks else 0, r), chess.square(5 if ks else 3, r)}
    if b0.is_en_passant(mv):
        tgt_sq.add(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
    tgt, non = {}, {}
    for sq in chess.SQUARES:
        p = b0.piece_at(sq)
        if p is None:
            continue
        n = w.piece_for_square(chess.square_name(sq))
        if n is None:
            continue
        (tgt if sq in tgt_sq else non)[f"{p.symbol()}{chess.square_name(sq)}"] = [int(g) for g in np.flatnonzero(m.geom_bodyid == w.bid[n])]
    moved = f"{b0.piece_at(mv.from_square).symbol()}{chess.square_name(mv.from_square)}"
    d = mujoco.MjData(m); d.qpos[:] = w.d.qpos
    rows, part_min = [], {}
    for k, q in enumerate(tr):
        for a, v in zip(rb["qadr"], q[:6]):
            d.qpos[a] = v
        mujoco.mj_kinematics(m, d)
        best = (CAP * 1000, None, None); tb = (CAP * 1000, None)
        for pn, gs in non.items():
            for pg in gs:
                for g in arm:
                    x = 1000 * mujoco.mj_geomDistance(m, d, g, pg, CAP, None)
                    if x < best[0]:
                        best = (x, pn, gname(g))
                    if x < part_min.get(gname(g), (CAP * 1000,))[0]:
                        part_min[gname(g)] = (round(x, 2), pn, k, phases[k])
        for pg in tgt.get(moved, []):
            for g in arm:
                if pad(g):
                    continue
                x = 1000 * mujoco.mj_geomDistance(m, d, g, pg, CAP, None)
                if x < tb[0]:
                    tb = (x, gname(g))
        ha = min([1000 * mujoco.mj_geomDistance(m, d, a, b, CAP, None) for a in mount for b in prox] or [CAP * 1000])
        hb = min([1000 * mujoco.mj_geomDistance(m, d, a, b, CAP, None) for a in mount for b in slab] or [CAP * 1000])
        rows.append(dict(tick=k, phase=phases[k], non_mm=round(best[0], 2), piece=best[1], part=best[2], tgt_mm=round(tb[0], 2), tgt_part=tb[1],
                         h_arm=round(ha, 1), h_board=round(hb, 1)))
    wn = min(rows, key=lambda r: r["non_mm"]); wt = min(rows, key=lambda r: r["tgt_mm"])
    by = {}
    for r in rows:
        by[r["phase"]] = min(by.get(r["phase"], 1e9), r["non_mm"])
    return dict(moved=moved, targets=sorted(tgt), ticks=len(tr), roll_min_deg=round(float(np.degrees(tr[:, 4].min())), 1),
                roll_max_deg=round(float(np.degrees(tr[:, 4].max())), 1), non_min_mm=wn["non_mm"], non_piece=wn["piece"], non_part=wn["part"],
                non_phase=wn["phase"], non_tick=wn["tick"], tgt_nonpad_min_mm=wt["tgt_mm"], tgt_nonpad_part=wt["tgt_part"], tgt_nonpad_phase=wt["phase"],
                housing_arm_mm=min(r["h_arm"] for r in rows), housing_board_mm=min(r["h_board"] for r in rows),
                ticks_non_below_0p6=sum(r["non_mm"] < 0.6 for r in rows), ticks_non_below_0=sum(r["non_mm"] < 0 for r in rows),
                non_by_phase={k: round(v, 2) for k, v in by.items()}, parts=dict(sorted(part_min.items(), key=lambda kv: kv[1][0])[:6])), rows
