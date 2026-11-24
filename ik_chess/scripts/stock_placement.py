"""Where should the team put the folding board (and how high the book should be) so the STOCK SO-101 can grasp every square? (issue #142, nov21 rig)
Placement parameters (robot-base frame, metres in the code, mm on the command line): board shift dx (lateral, + = +x) and dy (+ = away from the arm; negative = toward the arm), board yaw about its centre, base height
(book thickness) `raise`. The measured rig (calib/) is the starting point: dx = dy = yaw = 0, raise = 43.1 mm.

  screen:  python stock_placement.py screen BAND.json OUT.json      ranks placements with the radial reach bands of stock_reach_band.py (point IK, 5 mm quantised)
  verify:  python stock_placement.py verify OUT.json --raise-mm R --dx DX --dy DY --yaw Y [--types KQRBNP] [--squares a1,..]
           full planner check on the Twin: for every square and piece type (the black piece of that type moved onto the square, every other piece on its start square),
           plan_descent with tilt <= 15 deg, wrist >= wrist_stop_margin_deg from its stop, floor/board/neighbour clearance gates; the parking pose and the leave-home chain; and the keep-out
           distance of the book (nearest horizontal distance from the pan axis of any distal arm point below the book top plane during all descents).
Run from the repo root with PYTHONPATH= and HF_LEROBOT_CALIBRATION=$PWD/calib/lerobot."""
import argparse
import copy
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "robot"))

SQUARES = [f + r for r in "12345678" for f in "abcdefgh"]


def board_dict(dx_mm=0.0, dy_mm=0.0, yaw_deg=0.0):
    """calib/board_model.json moved by (dx, dy) mm and rotated by yaw about its centre."""
    d = json.loads((ROOT / "calib" / "board_model.json").read_text())
    c = np.array(d["center_mm"][:2], float)
    th = np.deg2rad(yaw_deg)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    t = np.array([dx_mm, dy_mm], float)

    def pt(p):
        p = np.asarray(p, float)
        return [*(c + R @ (p[:2] - c) + t), p[2]]

    def vec(v):
        v = np.asarray(v, float)
        return [*(R @ v[:2]), v[2]]

    d["corners_mm"] = {k: pt(v) for k, v in d["corners_mm"].items()}
    d["center_mm"] = pt(d["center_mm"])
    d["origin_mm"] = pt(d["origin_mm"])
    d["files_dir"] = vec(d["files_dir"])
    d["ranks_dir"] = vec(d["ranks_dir"])
    d["normal"] = vec(d["normal"])
    d["yaw_deg"] = float(d["yaw_deg"] + yaw_deg)
    return d


def layout_for_candidate(raise_mm, dx_mm, dy_mm, yaw_deg):
    from real.boardlayout import layout_from_board_model, load_model
    cfg = json.loads((ROOT / "calib" / "ik_real.json").read_text())
    setup = dict(cfg["setup"])
    setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    setup["arm_raise"] = raise_mm * 1e-3
    bm = load_model(board_dict(dx_mm, dy_mm, yaw_deg))
    return layout_from_board_model(bm, "black", setup, "stock"), bm


def square_polar(L, pan_xy, fwd):
    """-> {sq: (r_mm, phi_deg)} of every square centre from the pan axis; phi from the arm's forward axis, + toward the arm's right."""
    side = np.array([fwd[1], -fwd[0]])
    out = {}
    for s in SQUARES:
        v = np.asarray(L.square_xy(s), float) - pan_xy
        out[s] = (float(np.linalg.norm(v)) * 1000, float(np.degrees(np.arctan2(v @ side, v @ fwd))))
    return out


def class_clearances(mo, qs6, target):
    """Smallest distance (m, capped at the 20 mm collision margin) along the descent `qs6` (joint paths incl. jaw) split by what the arm is near:
    (a) the grasped piece (pad margin), (b) every OTHER piece (neighbours), (c) the board slab / trays / clock and the table (floor for the distal geoms)."""
    import mujoco
    cl, w = mo.cl, mo.w
    A = set(cl.arm_g.tolist())
    T = set(cl.piece_g[target].tolist())
    N = set()
    for n, gs in cl.piece_g.items():
        if n != target:
            N |= set(gs.tolist())
    S = set(cl.static_g.tolist())
    best = dict(target=0.02, neighbours=0.02, static=0.02, floor=1.0)
    for q in mo.densify(qs6):
        pd = cl.pd
        pd.qpos[:] = w.d.qpos
        for a_, v in zip(cl.rb["qadr"], q):
            pd.qpos[a_] = v
        mujoco.mj_kinematics(cl.pm, pd)
        mujoco.mj_collision(cl.pm, pd)
        c = pd.contact
        for i in range(pd.ncon):
            g1, g2 = int(c.geom1[i]), int(c.geom2[i])
            for ga, go in ((g1, g2), (g2, g1)):
                if ga in A:
                    d = float(c.dist[i])
                    if go in T:
                        best["target"] = min(best["target"], d)
                    elif go in N:
                        best["neighbours"] = min(best["neighbours"], d)
                    elif go in S:
                        best["static"] = min(best["static"], d)
        best["floor"] = min(best["floor"], cl.floor_clear(pd))
    return {k: round(v * 1000, 2) for k, v in best.items()}


# ---------------------------------------------------------------- stage A: screening with the radial bands -------------------------------------------------
def run_screen(a):
    band = json.loads(Path(a.band).read_text())
    rows = []
    for rm, row in band.items():
        raise_mm = float(rm)
        tabs = {}
        for t, per_phi in row["bands"].items():
            tabs[t] = {int(phi): [(r, f) for r, f, _, _ in ok] for phi, ok in per_phi.items()}
        tab_phis = sorted(next(iter(tabs.values())).keys())
        pan = np.array(row["pan_xy_mm"], float) * 1e-3
        for dy in np.arange(a.dy_min, a.dy_max + 1e-9, a.step):
            for dx in np.arange(-a.dx_max, a.dx_max + 1e-9, 10.0):
                for yaw in np.arange(-a.yaw_max, a.yaw_max + 1e-9, 4.0):
                    L, _ = layout_for_candidate(raise_mm, dx, dy, yaw)
                    fwd = np.array([-np.sin(np.deg2rad(L.robots[0][2])), np.cos(np.deg2rad(L.robots[0][2]))])
                    pol = square_polar(L, pan, fwd)
                    worst, worst_sq, nbad = 1e9, None, 0
                    for s, (r, phi) in pol.items():
                        ph = min(tab_phis, key=lambda x: abs(x - phi))
                        m_sq = 1e9
                        for t, tab in tabs.items():
                            rs = tab[ph]
                            rr = [x for x, f in rs]
                            step = rr[1] - rr[0]
                            i = int(round((r - rr[0]) / step))
                            if i < 0 or i >= len(rs) or not rs[i][1]:
                                m_sq = min(m_sq, -1.0)
                                continue
                            lo = i
                            while lo > 0 and rs[lo - 1][1]:
                                lo -= 1
                            hi = i
                            while hi < len(rs) - 1 and rs[hi + 1][1]:
                                hi += 1
                            m_sq = min(m_sq, min(r - rs[lo][0], rs[hi][0] - r) + step / 2)
                        if m_sq < 0:
                            nbad += 1
                        if m_sq < worst:
                            worst, worst_sq = m_sq, s
                    rows.append(dict(raise_mm=raise_mm, dx=float(dx), dy=float(dy), yaw=float(yaw), margin_mm=round(worst, 1), worst_sq=worst_sq, n_bad=nbad,
                                     r_min=round(min(p[0] for p in pol.values()), 1), r_max=round(max(p[0] for p in pol.values()), 1)))
    rows.sort(key=lambda r: (-r["margin_mm"], abs(r["dy"]) + abs(r["dx"]) * 0.5 + abs(r["yaw"]) + abs(r["raise_mm"] - 43.1) * 0.5))
    Path(a.out).write_text(json.dumps(rows[:2000]))
    ok = [r for r in rows if r["n_bad"] == 0]
    print(f"{len(rows)} candidates, {len(ok)} with every square inside the screening band for every piece type")
    for r in rows[:25]:
        print(r)


# ---------------------------------------------------------------- stage B: full planner check ---------------------------------------------------------------
def run_verify(a):
    import chess
    import mujoco
    sys.path.insert(0, str(ROOT / "ik_chess" / "scripts"))
    from stock_reach_band import make_twin
    from real.boardlayout import load_model
    from ik_chess.motion import Fail
    bm = load_model(board_dict(a.dx, a.dy, a.yaw))
    tw, cfg = make_twin(a.raise_mm * 1e-3, bm)
    w, mo, L = tw.w, tw.mo, tw.L
    mo.tilts = tuple(t for t in mo.tilts if abs(t) <= 15.0)
    if a.gh_mm:                              # per-type grasp heights above the board (mm), e.g. "K=27,Q=27,B=22,R=21,N=17.5,P=17"; types not listed keep the planner's choice
        from ik_chess.motion import radius_at
        ov = {k_.strip(): float(v_) * 1e-3 for k_, v_ in (x.split("=") for x in a.gh_mm.split(","))}
        _spec0 = mo.spec

        def spec0(n, _s=_spec0):
            typ, gh, rg, hh = _s(n)
            t = w.typ[n]
            if t in ov:
                gh = ov[t]
                rg = radius_at(typ, gh, L.piece_scale, L.piece_set)
            return typ, gh, rg, hh
        mo.spec = spec0
    if a.knight_gh_mm:                       # grasp the knight at this height above the board (mm) instead of the planner's choice
        from ik_chess.motion import radius_at
        _spec = mo.spec

        def spec(n, _s=_spec):
            typ, gh, rg, hh = _s(n)
            if typ == "knight":
                gh = a.knight_gh_mm * 1e-3
                rg = radius_at(typ, gh, L.piece_scale, L.piece_set)
            return typ, gh, rg, hh
        mo.spec = spec
    board = chess.Board()
    tw.player.reset(board)
    pan = np.asarray(tw.kin.pan_xy, float)
    names = {t: f"b_{t}_0" for t in "KQRBNP"}
    start_xy = {n: np.array(w.pos(n)) for n in w.names}
    book_top = L.arm_raise
    ready = mo.ready_pose()
    park = {}
    # parking pose and leave-home chains
    from ik_chess import arm as A
    q0 = np.asarray(A.HOME_Q, float).copy()
    r_ = ready.copy()
    r_[5], r_[4] = q0[5], q0[4]
    chains = []
    for ci, mid in enumerate(mo._mids(q0, r_)):
        pts, prev = [], q0
        for q in mid + [r_]:
            pts += mo._joint_path(prev, q)
            prev = q
        chains.append(round(float(mo.check(pts)) * 1000, 2))
    park = dict(home_deg=np.degrees(q0[:5]).round(1).tolist(), ready_deg=np.degrees(ready[:5]).round(1).tolist(), leave_home_chain_clearance_mm=chains, leave_home_ok=any(c >= mo.min_clear * 1000 for c in chains))
    lo3, hi3 = tw.w.srv.strict_range[0][3], tw.w.srv.strict_range[1][3]
    out = dict(params=dict(raise_mm=a.raise_mm, dx=a.dx, dy=a.dy, yaw=a.yaw), park=park, cells={}, gates=dict(min_clear_mm=mo.min_clear * 1000, nb_min_mm=mo.nb_min * 1000, tilt_max=15.0, wrist_margin_deg=cfg.wrist_stop_margin_deg))
    far = np.array([3.0, 3.0])
    squares = a.squares.split(",") if a.squares else SQUARES
    t0 = time.time()
    keepout = 1e9
    for typ in a.types:
        name = names[typ]
        for s in squares:
            occ = {v: k for k, v in tw.player.sq2name.items()}.get(name)        # the piece's own start square
            # clear the target square (its occupant leaves) and the test piece's start square is vacated (it is the piece being moved)
            tw.player.reset(board)
            sq2n = dict(tw.player.sq2name)
            other = sq2n.get(s)
            if other and other != name:
                w.put(other, far, 0.0)
            c = np.asarray(L.square_xy(s), float)
            w.put(name, c, 0.0)
            mujoco.mj_forward(w.m, w.d)
            cell = dict(ok=False)
            try:
                plan = mo.plan_descent(name, c, ready[:5], mo.z_top)
            except Fail as e:
                plan, cell["why"] = None, str(e)
            if plan is not None:
                qs = np.asarray(plan["qs"], float)
                wf = np.degrees(qs[:, 3])
                cell.update(tilt=float(plan["tilt"]), clear_mm=round(plan["clear"] * 1000, 2), nb_mm=round(plan.get("nb", -1) * 1000, 2), blocked=bool(plan.get("blocked")),
                            wrist_margin_deg=round(float(min(np.degrees(hi3) - wf.max(), wf.min() - np.degrees(lo3))) + cfg.wrist_stop_margin_deg, 2), r_mm=round(float(np.linalg.norm(c - pan)) * 1000, 1))
                # keep-out of the book: horizontal distance from the pan axis of distal points below the book-top plane
                tcp_zmin = 1e9
                for q in qs:
                    P = tw.points_of(q)
                    tcp_zmin = min(tcp_zmin, float(P[0, 2]))
                    lowp = P[P[:, 2] < book_top]
                    if len(lowp):
                        d_ = float(np.linalg.norm(lowp[:, :2] - pan, axis=1).min()) * 1000
                        keepout = min(keepout, d_)
                        cell["below_book_plane_min_r_mm"] = round(min(cell.get("below_book_plane_min_r_mm", 1e9), d_), 1)
                cell["tcp_z_min_mm"] = round(tcp_zmin * 1000, 1)
                try:
                    cell["classes_mm"] = class_clearances(mo, mo.with_g(qs, plan["g_open"]), name)
                except Exception as e_:
                    cell["classes_mm"] = {"err": str(e_)[:60]}
                cell["gh_mm"] = round(float(plan.get("gh", 0.0)) * 1000, 2)
                cell["ok"] = (not cell["blocked"]) and abs(cell["tilt"]) <= 15.0 + 1e-9 and cell["wrist_margin_deg"] >= cfg.wrist_stop_margin_deg - 0.25 and cell["clear_mm"] >= mo.min_clear * 1000 - 1e-6 and cell["nb_mm"] >= mo.nb_min * 1000 - 1e-6
            out["cells"][f"{typ}:{s}"] = cell
            w.put(name, start_xy[name][:2], 0.0)
            if other and other != name:
                w.put(other, start_xy[other][:2], 0.0)
        print(f"{typ}: {sum(1 for k, v in out['cells'].items() if k[0] == typ and v['ok'])}/{len(squares)} squares ok, {time.time() - t0:.0f} s", flush=True)
    out["book_keepout_mm"] = None if keepout > 1e8 else round(keepout, 1)
    cells = [v for v in out["cells"].values() if v.get("ok")]
    out["summary"] = dict(n_cells=len(out["cells"]), n_ok=len(cells),
                          min_clear_mm=min((c["clear_mm"] for c in cells), default=None), min_nb_mm=min((c["nb_mm"] for c in cells), default=None),
                          min_wrist_margin_deg=min((c["wrist_margin_deg"] for c in cells), default=None), max_tilt=max((abs(c["tilt"]) for c in cells), default=None),
                          r_range_mm=[min((c["r_mm"] for c in cells), default=None), max((c["r_mm"] for c in cells), default=None)],
                          failing=[k for k, v in out["cells"].items() if not v.get("ok")])
    nb = [(k, v["classes_mm"]["neighbours"]) for k, v in out["cells"].items() if v.get("ok") and "neighbours" in v.get("classes_mm", {})]
    st = [(k, v["classes_mm"]["static"]) for k, v in out["cells"].items() if v.get("ok") and "static" in v.get("classes_mm", {})]
    tg = [(k, v["classes_mm"]["target"]) for k, v in out["cells"].items() if v.get("ok") and "target" in v.get("classes_mm", {})]
    fl = [(k, v["classes_mm"]["floor"]) for k, v in out["cells"].items() if v.get("ok") and "floor" in v.get("classes_mm", {})]
    out["summary"]["real_world"] = dict(
        n=len(nb), neighbours_ge3=round(sum(1 for k, x in nb if x >= 3) / max(len(nb), 1), 3), neighbours_ge5=round(sum(1 for k, x in nb if x >= 5) / max(len(nb), 1), 3),
        neighbours_min=min((x for k, x in nb), default=None), worst_neighbours=sorted(nb, key=lambda t: t[1])[:12],
        target_pad_min=min((x for k, x in tg), default=None), worst_target=sorted(tg, key=lambda t: t[1])[:8],
        static_min=min((x for k, x in st), default=None), worst_static=sorted(st, key=lambda t: t[1])[:8], floor_min=min((x for k, x in fl), default=None))
    Path(a.out).write_text(json.dumps(out, default=float))
    print(json.dumps(out["summary"]), json.dumps(out["park"]), "book_keepout_mm", out["book_keepout_mm"])


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("screen")
    s.add_argument("band"), s.add_argument("out")
    s.add_argument("--dy-min", type=float, default=-120.0), s.add_argument("--dy-max", type=float, default=20.0), s.add_argument("--step", type=float, default=5.0)
    s.add_argument("--dx-max", type=float, default=60.0), s.add_argument("--yaw-max", type=float, default=12.0)
    v = sub.add_parser("verify")
    v.add_argument("out")
    v.add_argument("--raise-mm", type=float, default=43.1), v.add_argument("--dx", type=float, default=0.0), v.add_argument("--dy", type=float, default=0.0), v.add_argument("--yaw", type=float, default=0.0)
    v.add_argument("--types", default="KQRBNP"), v.add_argument("--squares", default=None), v.add_argument("--knight-gh-mm", type=float, default=None), v.add_argument("--gh-mm", default=None)
    a = ap.parse_args()
    (run_screen if a.cmd == "screen" else run_verify)(a)


if __name__ == "__main__":
    main()
