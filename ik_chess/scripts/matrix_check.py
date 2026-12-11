"""Independent test matrix for issue #146: boards x piece sets x arms, varied independently (a set is never scaled to a board; a set that does not fit is refused).
One combination per run:
    python matrix_check.py ARM BOARD SET OUT.json [--raise-mm 5.5] [--planner] [--types KQRBNP]
ARM: stock | long; BOARD: team27 (27.25 mm, 2.1 mm hinge) | b35 | b45 | b50 | b57; SET: measured (calib/piece_profiles.json) | a library set name (assets/piece_sets.json, REAL size) | kripner | slim | ...
Stage 1 (always): fit check; radial reach band per piece type (point IK: grasp height and 35 mm above it, tilt <= 15 deg, wrist >= 3 deg inside the model's stop); the placement window (distance of the
board's near edge from the pan axis) in which every square of the board lies inside every type's band; the best placement = the middle of that window.
Stage 2 (always): every square x piece type at the best placement: IK column (the planner's `column`) exists for some heading and tilt <= 15 deg.
Stage 3 (--planner): the planner's own descent (plan_descent: collision gates against the start-position neighbours, the board, the table), with the clearance split of stock_placement.py.
Grasp heights: from the piece's own radius profile (real/grasp_height.py: pad contact inside a flat band), never a fraction of a board-scaled size. Run from the repo root with PYTHONPATH= (MUJOCO_GL=osmesa)."""
import argparse
import json
import sys
import time
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "robot"))
from ik_chess import arm as A  # noqa: E402
from ik_chess import geometry as G  # noqa: E402
from ik_chess.geometry import PIECE_SETS, PieceSetDoesNotFit, layout_for  # noqa: E402
from ik_chess.motion import YAWS, Skills, radius_at  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402
from real.grasp_height import MAX_Z_FRAC, PREFER_HIGH, choose_height, profile_samples  # noqa: E402

SQUARES = [f + r for r in "12345678" for f in "abcdefgh"]
BOARDS = {                                   # square, border, hinge gap, board top height (m): the team's measured board and realistic others
    "team27": dict(square=0.02725, border=0.015, hinge=0.0021, thick=0.01352),
    "b30": dict(square=0.030, border=0.015, hinge=0.0, thick=0.012),        # stock-arm band probe (between the team board and 35 mm)
    "b32": dict(square=0.032, border=0.015, hinge=0.0, thick=0.012),
    "b35": dict(square=0.035, border=0.015, hinge=0.0, thick=0.012),
    "b45": dict(square=0.045, border=0.020, hinge=0.0, thick=0.015),
    "b50": dict(square=0.050, border=0.025, hinge=0.0, thick=0.018),
    "b57": dict(square=0.057, border=0.025, hinge=0.0, thick=0.020),
}
ARMS = {"stock": "stock", "long": "ext:140,150"}
TYPES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}
WRIST_MARGIN_DEG = 3.0


def resolve_set(name):
    if name == "measured":
        return G.register_piece_profiles(ROOT / "calib" / "piece_profiles_team.json")   # the team27 cells: the team's measured set (the long rig owns calib/piece_profiles.json, PR #610)
    if name not in PIECE_SETS:
        raise SystemExit(f"unknown piece set {name}")
    return name


WRIST = "none"          # "team": the team's measured camera housing (real/wrist_housing.py, calib/ik_real.json setup.wrist_housing + wrist_hand_eye.json) on every gripper; set by --wrist


def team_housing():
    from real.wrist_housing import housing_geoms
    spec = json.loads((ROOT / "calib" / "ik_real.json").read_text())["setup"]["wrist_housing"]
    return housing_geoms(ROOT / "calib" / "wrist_hand_eye.json", spec)


def make_layout(arm, board, pset, near_gap, raise_m):
    b = BOARDS[board]
    L = layout_for(b["square"], ARMS[arm], border=b["border"], piece_set=pset, near_gap=near_gap)      # raises PieceSetDoesNotFit (never rescales)
    L = L.with_(hinge_gap=b["hinge"], board_thick=b["thick"], arm_raise=raise_m)
    return L.with_(wrist_geoms=team_housing()) if WRIST == "team" else L


def grasp_heights(L):
    """TCP grasp height per type (m): the planner's own chooser (real/grasp_height.choose_all, the code path of the runner's Twin._choose_grasp_heights) on the set's profile at its ABSOLUTE size.
    Preferred heights: the planner's table, except the team's per-type preferences (queen 0.6 h, pawn 0.7 h) which only set the PREFERRED height; the chooser then takes the nearest band where the
    whole pad contact is on a flat part of the profile (never a fixed fraction)."""
    import ik_chess.motion as M
    from real.grasp_height import choose_all
    sc = L.piece_scale
    tmp = L.piece_set + "__abs"                     # the set at real size, so the chooser (which reads native profile numbers) sees metres
    PIECE_SETS[tmp] = {t: dict(h=p["h"] * sc, mass=p["mass"], r=[x * sc for x in p["r"]], dz=p.get("dz", 0.005) * sc) for t, p in PIECE_SETS[L.piece_set].items()}
    kr = PIECE_SETS["kripner"]
    team_pref = {"queen": 0.6, "pawn": 0.7}
    pref = {}
    for typ in kr:
        g = M.GRASP_H[typ] * PIECE_SETS[tmp][typ]["h"] / kr[typ]["h"]
        if typ in team_pref:
            g = team_pref[typ] * PIECE_SETS[tmp][typ]["h"]
        pref[typ] = g - (0.013 if typ == "knight" else 0.0)
    rep = choose_all(tmp, pref, 4.0, 8.0, 0.3)
    out = {}
    for typ, r in rep.items():
        last = (len(PIECE_SETS[tmp][typ]["r"]) - 1) * PIECE_SETS[tmp][typ]["dz"]          # the last measured sample height: above it the profile is unknown
        out[typ] = dict(height_m=float(r["height_m"]), slope_deg=float(r["slope_deg"]), ok=bool(r["ok"]), preferred_m=float(pref[typ]), unmeasured_top=bool(r["height_m"] + 0.002 > last + 1e-9 and last < PIECE_SETS[tmp][typ]["h"] - 1e-9))
    return out


def build(arm, board, pset, near_gap, raise_m):
    L = make_layout(arm, board, pset, near_gap, raise_m)
    w = SimWorld(L, seed=1, offset_frac=0.0, arm=ARMS[arm])
    w.setup(chess.Board())
    mo = Skills(w, 0, log=lambda *a: None)
    mo.tilts = tuple(t for t in mo.tilts if abs(t) <= 15.0)
    gh = grasp_heights(L)
    _spec = mo.spec

    def spec(n, _s=_spec):
        typ, g0, rg, hh = _s(n)
        g = gh[typ]["height_m"]
        return typ, g, radius_at(typ, g, L.piece_scale, L.piece_set), hh
    mo.spec = spec
    return L, w, mo, gh


def point_ok(mo, kin, L, typ, name, xy):
    """Point IK at the grasp height and 35 mm above it for some heading, tilt <= 15 deg: (ok, tilt)."""
    _t, gh, rg, _h = mo.spec(name)
    zb = L.board_top
    seed = np.array([0.0, -0.3, 0.9, 1.0, 0.0])
    for tilt in (0.0, 15.0, -15.0, 8.0, -8.0):
        for yaw in YAWS[::6]:
            tcp = mo.tcp_from_center(xy, rg, yaw)
            q, ok = seed, True
            for z in (zb + gh + 0.035, zb + gh):
                q5, e, te, he = kin.solve([tcp[0], tcp[1], z], yaw, tilt, q, iters=60)
                if not (e < 6e-4 and te < 2.0 and abs(he) < 0.07):
                    ok = False
                    break
                q = q5
            if ok:
                return True, tilt
    return False, None


def radial_bands(L, w, mo, rstep):
    """Reach band [lo, hi] (m from the pan axis, straight ahead) per piece type, from point IK."""
    pan = np.asarray(w.kin.pan_xy, float)
    fwd = np.array([-np.sin(np.deg2rad(L.robots[0][2])), np.cos(np.deg2rad(L.robots[0][2]))])
    bands = {}
    for t, typ in TYPES.items():
        name = f"b_{t}_0"
        ok = []
        for r in np.arange(0.03, 0.62, rstep):
            ok.append((float(r), point_ok(mo, w.kin, L, typ, name, pan + r * fwd)[0]))
        good = [r for r, f in ok if f]
        # the longest contiguous run
        best, cur = (None, None), None
        for r, f in ok:
            if f:
                cur = (r, r) if cur is None else (cur[0], r)
                if best[0] is None or cur[1] - cur[0] > best[1] - best[0]:
                    best = cur
            else:
                cur = None
        bands[t] = best if best[0] is not None else None
    return bands


def placement_window(arm, board, pset, raise_m, bands, w):
    """Near-edge gaps g (pan axis to the first rank) for which every square of every type lies inside its band: -> (window list, best g, margin mm)."""
    pan = np.asarray(w.kin.pan_xy, float)
    res = []
    for g in np.arange(0.030, 0.300, 0.005):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")        # the scan asks for gaps the long arm's minimum (80 mm) raises: the layout's own gap is read back below
            L = make_layout(arm, board, pset, float(g), raise_m)
        g_eff = float(L.center[1] - 0.0388 - 4 * L.square)         # the gap the layout really has (border rule, long-arm minimum)
        worst = 1e9
        for sq in SQUARES:
            v = np.asarray(L.square_xy(sq), float) - pan
            r = float(np.linalg.norm(v))
            for t, bd in bands.items():
                if bd is None:
                    worst = -1e9
                    break
                worst = min(worst, r - bd[0], bd[1] - r)
        res.append((g_eff, worst))
    seen = {}
    for g, m in res:
        seen[round(g, 4)] = max(m, seen.get(round(g, 4), -1e9))
    gs = sorted(seen)
    ok = [g for g in gs if seen[g] > 0]
    if not ok:
        return [], None, float(max(seen.values()) * 1000 if seen else -1e9)
    best = max(ok, key=lambda g: seen[g])
    return [min(ok), max(ok)], best, seen[best] * 1000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("arm"), ap.add_argument("board"), ap.add_argument("set"), ap.add_argument("out")
    ap.add_argument("--raise-mm", type=float, default=5.5)
    ap.add_argument("--wrist", default="team", choices=("none", "team", "official"), help="team: the team's measured housing; official: hex-nut mount + 32x32 module (IK_WRIST_HW=1, src/robot/wrist_hw.py)")
    ap.add_argument("--near-gap-mm", type=float, default=None, help="use this near edge (mm from the pan axis) instead of the best one of the reach-band window")
    ap.add_argument("--planner", action="store_true")
    ap.add_argument("--types", default="KQRBNP")
    ap.add_argument("--rstep", type=float, default=0.010)
    a = ap.parse_args()
    global WRIST
    WRIST = a.wrist
    import os
    if a.wrist == "official":
        os.environ["IK_WRIST_HW"] = "1"
    else:
        os.environ.pop("IK_WRIST_HW", None)
    t0 = time.time()
    pset = resolve_set(a.set)
    rec = dict(arm=a.arm, board=a.board, set=a.set, resolved_set=pset, square_mm=BOARDS[a.board]["square"] * 1000, raise_mm=a.raise_mm, king_mm=None)
    try:
        L = make_layout(a.arm, a.board, pset, 0.10, a.raise_mm * 1e-3)
    except PieceSetDoesNotFit as e:
        rec.update(status="does_not_fit", message=str(e))
        Path(a.out).write_text(json.dumps(rec))
        print("DOES NOT FIT:", e)
        return
    rec["king_mm"] = L.piece_height("king") * 1000
    rec["footprint_mm"] = {t: round(v * 1000, 1) for t, v in G.piece_footprint(pset).items()}
    # the wrist stays >= 3 deg inside the model's stop (the team's rig uses the measured stop; here the model's range)
    A.LO[3] += np.deg2rad(WRIST_MARGIN_DEG)
    A.HI[3] -= np.deg2rad(WRIST_MARGIN_DEG)
    L0, w0, mo0, gh = build(a.arm, a.board, pset, 0.10, a.raise_mm * 1e-3)
    rec["grasp_heights_mm"] = {t: round(v["height_m"] * 1000, 1) for t, v in gh.items()}
    rec["grasp_unmeasured_top"] = [t for t, v in gh.items() if v["unmeasured_top"]]
    bands = radial_bands(L0, w0, mo0, a.rstep)
    rec["bands_mm"] = {t: (None if b is None else [round(b[0] * 1000), round(b[1] * 1000)]) for t, b in bands.items()}
    win, best, margin = placement_window(a.arm, a.board, pset, a.raise_mm * 1e-3, bands, w0)
    if a.near_gap_mm is not None:
        best = a.near_gap_mm / 1000.0                 # a fixed placement: no window search
        rec["fixed_near_gap_mm"] = a.near_gap_mm
    rec["wrist"] = a.wrist
    rec["placement_window_m"] = win
    rec["placement_margin_mm"] = margin
    if best is None:
        rec.update(status="no_placement", message="no board position puts every square inside every piece type's reach band (point IK, tilt <= 15 deg, wrist >= 3 deg)", seconds=round(time.time() - t0))
        Path(a.out).write_text(json.dumps(rec))
        print("NO PLACEMENT", rec["bands_mm"], margin)
        return
    del w0, mo0
    L1, w1, mo1, gh1 = build(a.arm, a.board, pset, best, a.raise_mm * 1e-3)
    pan = np.asarray(w1.kin.pan_xy, float)
    rec["best_near_gap_mm"] = round(best * 1000, 1)
    rec["near_edge_from_pan_axis_mm"] = round(best * 1000, 1)
    rec["far_edge_from_pan_axis_mm"] = round((best + 8 * L1.square + L1.hinge_gap) * 1000, 1)
    cells, bad = {}, []
    seed = np.array([0.0, -0.3, 0.9, 1.0, 0.0])
    for t in a.types:
        typ = TYPES[t]
        name = f"b_{t}_0"
        for sq in SQUARES:
            xy = np.asarray(L1.square_xy(sq), float)
            ok, tilt = point_ok(mo1, w1.kin, L1, typ, name, xy)
            cells[f"{t}:{sq}"] = dict(ok=ok, tilt=tilt, r_mm=round(float(np.linalg.norm(xy - pan)) * 1000, 1))
            if not ok:
                bad.append(f"{t}:{sq}")
    rec["screen"] = dict(n_cells=len(cells), n_ok=len(cells) - len(bad), failing=bad)
    if a.planner:
        from stock_placement import class_clearances
        import mujoco
        sq2n = {}
        pl = chess.Board()
        from ik_chess.player import Player
        player = Player(w1, mo1, "oracle")
        player.reset(pl)
        far = np.array([3.0, 3.0])
        start_xy = {n: np.array(w1.pos(n)) for n in w1.names}
        pcells = {}
        for t in a.types:
            name = f"b_{t}_0"
            for sq in SQUARES:
                player.reset(pl)
                sq2n = dict(player.sq2name)
                other = sq2n.get(sq)
                if other and other != name:
                    w1.put(other, far, 0.0)
                c = np.asarray(L1.square_xy(sq), float)
                yaw0 = float(mo1.knight_facings(name)[2]) if t == "N" else 0.0          # a knight faces the opponent (the planner's own convention); at yaw 0 its head sits on the gripper body
                w1.put(name, c, yaw0)
                mujoco.mj_forward(w1.m, w1.d)
                cell = dict(ok=False)
                try:
                    plan = mo1.plan_descent(name, c, seed, mo1.z_top)
                except Exception as e:      # noqa: BLE001
                    plan, cell["why"] = None, str(e)[:80]
                if plan is not None:
                    cell.update(tilt=float(plan["tilt"]), clear_mm=round(plan["clear"] * 1000, 2), blocked=bool(plan.get("blocked")))
                    try:
                        cell["classes_mm"] = class_clearances(mo1, mo1.with_g(plan["qs"], plan["g_open"]), name)
                    except Exception as e_:      # noqa: BLE001
                        cell["classes_mm"] = {"err": str(e_)[:60]}
                    cell["ok"] = (not cell["blocked"]) and abs(cell["tilt"]) <= 15.0 + 1e-9 and cell["clear_mm"] >= mo1.min_clear * 1000 - 1e-6
                pcells[f"{t}:{sq}"] = cell
                w1.put(name, start_xy[name][:2], 0.0)
                if other and other != name:
                    w1.put(other, start_xy[other][:2], 0.0)
        okc = [v for v in pcells.values() if v.get("ok")]
        nb = [v["classes_mm"]["neighbours"] for v in okc if "neighbours" in v.get("classes_mm", {})]
        st = [v["classes_mm"]["static"] for v in okc if "static" in v.get("classes_mm", {})]
        fl = [v["classes_mm"]["floor"] for v in okc if "floor" in v.get("classes_mm", {})]
        tg = [v["classes_mm"]["target"] for v in okc if "target" in v.get("classes_mm", {})]
        rec["planner"] = dict(n_cells=len(pcells), n_ok=len(okc), cells=pcells, failing=[k for k, v in pcells.items() if not v.get("ok")], max_tilt=max((abs(v["tilt"]) for v in okc), default=None),
                              pad_min_mm=min(tg, default=None), neighbours_min_mm=min(nb, default=None), board_trays_min_mm=min(st, default=None), table_min_mm=min(fl, default=None))
    rec.update(status="ok", seconds=round(time.time() - t0))
    Path(a.out).write_text(json.dumps(rec, default=float))
    print(json.dumps({k: v for k, v in rec.items() if k not in ("footprint_mm",)}, default=float)[:1500])


if __name__ == "__main__":
    main()
