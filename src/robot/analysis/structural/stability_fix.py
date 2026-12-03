"""Base hold-down / platform design for the final long arm (+140 upper / +150 forearm), follower AND leader (issue #53, bead cb-53).

Step 1 (`--dump`, run through dibs): load-case wrenches of the robot on its base (stability_whole.Arm: MuJoCo inverse dynamics, spring on, rotor
inertia, external forces only), full grid, written to the scratch dir as .npz (never committed).
Step 2 (`--analyse`): tipping / sliding / hold-down of
  (a) the 250x250x12 mm plate held at its 4 corners (wood screws / C-clamps / M4 bolts, with real capacities),
  (b) one shared 18 mm ply platform (600x600 follower only; 600x900 two robots facing each other) free-standing and with edge clamps / screws,
plus the sheet bending tilt.  See the DESIGN block below for every assumed number.
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                      # noqa: E402
from common import SCRATCH, RESULTS, SPRING_TAG               # noqa: E402

EXT = (140.0, 150.0)
G = 9.81
NPZ = SCRATCH / f"stab_u140_f150{SPRING_TAG}.npz"
OUT = RESULTS / "stability"


def dump(ext=EXT, quick=False):
    t0 = time.time()
    fol, led = sw.Arm(0.06, ext=ext), sw.Arm(0.0, ext=ext)
    Qs = sw.filter_poses(fol, sw.pose_grid((5, 5, 5, 3) if quick else (9, 9, 9, 7)))
    Qd = sw.filter_poses(fol, sw.pose_grid((5, 5, 5, 3) if quick else (7, 7, 7, 5)))
    U = sw.sphere(60 if quick else 162)
    rfar, far = sw.far_q(ext)
    Q1 = np.vstack([Qs, far])
    D = {"far_reach_mm": rfar, "far_q": far, "O": fol.O, "zO": fol.O[2], "base_com": fol.base_com, "base_mass": fol.base_mass}
    def put(tag, W, extra=()):
        D[f"{tag}_F"], D[f"{tag}_M"], D[f"{tag}_info"] = W["F"], W["M"], W["info"]
        for k in extra:
            D[f"{tag}_{k}"] = W[k]
    put("fol_static", sw.static_data(fol, Q1)); put("led_static", sw.static_data(led, Q1))
    cmd, ach, stl, st = sw.dynamic_data(fol, Qd)
    put("fol_dyn_ach", ach); put("fol_dyn_stall", stl)
    SD = sw.stall_data(fol, Qs, U); put("fol_stall", SD, ("cls", "tcp", "s"))
    HD = sw.hand_data(led, Qs, U, 20.0); put("led_hand", HD, ("cls",))
    am, aw = sw.accel_limits(fol, Qd)
    D["accel_min"] = am; D["dyn_frac_torque_limited"] = st["frac_amax_torque_limited"]
    np.savez_compressed(NPZ, **{k: np.asarray(v) for k, v in D.items()})
    print(f"dumped {NPZ} in {time.time()-t0:.0f} s; stall {len(SD['F'])}, hand {len(HD['F'])}, dyn {len(ach['F'])}", flush=True)


# ------------------------------------------------------------------ DESIGN assumptions (all hardware numbers are stated assumptions)
SF_STATIC, SF_DYN, SF_FAULT = 2.0, 2.0, 1.5
PLATE = dict(X=0.25, Y=0.25, t=0.012, mass=0.45)                        # 250x250x12 ply (X along the arm direction at pan = 0)
PLY18 = 600.0 * 0.018                                                   # kg/m2 of 18 mm ply (600 kg/m3)
BOARD_MASS = 1.5                                                        # kg: board + pieces + clock, on the sheet
BOARD_SIDE = 0.456                                                      # 8 x 57 mm
PAN_FROM_REAR = 0.06                                                    # m: pan axis in from the rear edge of the sheet (base footprint behind it)
CAP = dict(
    screw_pull=250.0,        # N allowable withdrawal, #8 (4.2 mm) wood screw, ~18 mm thread in pine / 18 mm ply bench (~14 N/mm, NDS-style allowable; ultimate >= 3x)
    screw_pull_sheet=300.0,  # N, #8 x 45 mm, ~27 mm thread in the bench top
    screw_shear=250.0,       # N allowable lateral load of one #8 screw in pine
    m4_insert=600.0,         # N, M4 threaded insert / T-nut in 18 mm ply (ultimate ~1.5 kN); M4 8.8 bolt itself 3.3 kN proof, washer pull-through ~1 kN
    cclamp=500.0,            # N, 100 mm screw C-clamp, hand-tight (rated 2-4 kN, hand-tight is what the table can count on)
    spring_clamp=30.5,       # N each, the 61 N-total clamps assumed so far
)
MU_PAD = 0.3
EDGES = {"front": (1, 0), "rear": (-1, 0), "left": (0, 1), "right": (0, -1)}


def info_str(row):
    q = ",".join(f"{np.degrees(x):.0f}" for x in row[:4])
    return f"q=[{q}]deg" + (f" extra={np.round(row[4:7], 2).tolist()}" if np.any(row[4:7]) else "")


def rot(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def load_cases():
    D = np.load(NPZ, allow_pickle=True)
    g = lambda t: dict(F=D[t + "_F"], M=D[t + "_M"], info=D[t + "_info"])
    sub = lambda W, m: {k: v[m] for k, v in W.items()}
    c = {"fol": {}, "led": {}}
    c["fol"]["static"] = (g("fol_static"), SF_STATIC)
    c["fol"]["dyn_IK_torque_achievable"] = (g("fol_dyn_ach"), SF_DYN)
    c["fol"]["dyn_stall_bound"] = (g("fol_dyn_stall"), SF_DYN)
    st = g("fol_stall"); cls = D["fol_stall_cls"]; tcp = D["fol_stall_tcp"]
    c["fol"]["stall_fault"] = (st, SF_FAULT)
    c["fol"]["stall_collision"] = (st, SF_DYN)
    bd = (cls == "Fz+") & (tcp[:, 2] <= 0.10) & (tcp[:, 0] - D["O"][0] >= 0.20)
    c["fol"]["board_press_fault"] = (sub(st, bd), SF_FAULT)
    c["led"]["static"] = (g("led_static"), SF_STATIC)
    hd = g("led_hand"); hc = D["led_hand_cls"]
    c["led"]["hand20N_all"] = (hd, SF_DYN)
    for k in ("Fz+", "Fz-", "lateral"):
        c["led"][f"hand20N_{k}"] = (sub(hd, hc == k), SF_DYN)
    robot = dict(zO=float(D["zO"]), base_mass=float(D["base_mass"]), base_rel=D["base_com"] - D["O"])
    return c, robot, D


class Sheet:
    """Rigid rectangular support (X along the follower's arm at pan = 0, Y across; centred at the origin, top at z = 0, table at z = -t)
    carrying robots [dict(x, y, yaw)] (pan-axis position, heading), extra masses [(x, y, z, kg)] and hold-downs [dict(x, y, cap_pull, cap_lat)]."""

    def __init__(self, X, Y, t, mass, robots, robot_p, extra=(), holds=(), mu=0.3):
        self.X, self.Y, self.t, self.mass, self.robots, self.rp, self.holds, self.mu = X, Y, t, mass, robots, robot_p, list(holds), mu
        self.edges = {e: dict(n=np.array(n, float), a=np.cross([0, 0, 1.0], [n[0], n[1], 0.0]), P=np.array([n[0] * X / 2, n[1] * Y / 2, -t])) for e, n in EDGES.items()}
        self.masses = [(0.0, 0.0, -t / 2, mass)] + list(extra)
        for r in robots:
            b = rot(r["yaw"]) @ robot_p["base_rel"]
            self.masses.append((r["x"] + b[0], r["y"] + b[1], b[2] + robot_p["zO"], robot_p["base_mass"]))
        self.Wtot = sum(m[3] for m in self.masses) * G

    def span(self, e):
        return self.X if EDGES[e][0] else self.Y

    def rest(self):
        return {e: -sum(float(d["a"] @ np.cross(np.array(m[:3]) - d["P"], [0, 0, -m[3] * G])) for m in self.masses) for e, d in self.edges.items()}

    def over(self, ri, F, M):
        r = self.robots[ri]; R = rot(r["yaw"]); Fs, Ms = F @ R.T, M @ R.T
        O = np.array([r["x"], r["y"], self.rp["zO"]])
        return {e: (Ms + np.cross(O - d["P"], Fs)) @ d["a"] for e, d in self.edges.items()}

    def levers(self):
        return {e: np.array([-((np.array([h["x"], h["y"]]) - d["P"][:2]) @ d["n"][:2]) for h in self.holds]) for e, d in self.edges.items()}

    def r_mean(self):
        g = (np.arange(60) + 0.5) / 60
        Xg, Yg = np.meshgrid((g - 0.5) * self.X, (g - 0.5) * self.Y)
        return float(np.hypot(Xg, Yg).mean())


def slide_terms(sh, ri, W):
    r = sh.robots[ri]; R = rot(r["yaw"]); Fs, Ms = W["F"] @ R.T, W["M"] @ R.T
    Mz = Ms[:, 2] + (r["x"] * Fs[:, 1] - r["y"] * Fs[:, 0])
    return np.hypot(Fs[:, 0], Fs[:, 1]), np.abs(Mz), Fs[:, 2]


def assess(sh, combo, SF):
    """combo: [(robot index, W)] acting together (worst sample of each per edge, summed: conservative).  -> result dict."""
    rest = sh.rest(); lev = sh.levers(); cap = np.array([h["cap_pull"] for h in sh.holds])
    over = {e: 0.0 for e in EDGES}; where = {e: [] for e in EDGES}; Fh = Mz = Fup = 0.0
    for ri, W in combo:
        o = sh.over(ri, W["F"], W["M"])
        for e in EDGES:
            k = int(o[e].argmax()); over[e] += max(float(o[e][k]), 0.0); where[e].append(info_str(W["info"][k]))
        fh, mz, fz = slide_terms(sh, ri, W)
        Fh += fh.max(); Mz += mz.max(); Fup += max(fz.max(), 0.0)
    res = dict(SF_target=SF, rest_Nm=rest, over_Nm=over, Fh_N=float(Fh), Mz_Nm=float(Mz))
    sf_free = {e: (rest[e] / over[e] if over[e] > 1e-9 else np.inf) for e in EDGES}
    ef = min(sf_free, key=sf_free.get)
    N = max(sh.Wtot - Fup, 1e-9)
    slide_sf = 1.0 / max(Fh / (sh.mu * N) + Mz / (sh.mu * N * sh.r_mean()), 1e-12)
    res["free"] = dict(tip_SF=float(sf_free[ef]), tip_edge=ef, slide_SF=float(slide_sf), worst=where[ef], PASS=bool(sf_free[ef] >= SF and slide_sf >= SF))
    if sh.holds:
        sf_h = {e: ((rest[e] + float((cap * lev[e]).sum())) / over[e] if over[e] > 1e-9 else np.inf) for e in EDGES}
        eh = min(sf_h, key=sf_h.get)
        req, lv = {}, {}
        for e in EDGES:                               # equal pull on the far fasteners (lever > half the span) if there are any, else on all
            sel = lev[e] > sh.span(e) / 2; sel = sel if sel.any() else np.ones(len(lev[e]), bool)
            lv[e] = float(lev[e][sel].sum()); req[e] = max(0.0, SF * over[e] - rest[e]) / lv[e]
        er = max(req, key=req.get); n = len(sh.holds); rh = float(np.mean([np.hypot(h["x"], h["y"]) for h in sh.holds]))
        shear = SF * (Fh / n + Mz / (n * rh))
        clamp_like = all(h.get("clamp") for h in sh.holds)        # clamps: lateral resistance is pad friction, not a shear capacity
        if clamp_like:
            Fcap = (sh.mu * (N + cap.sum()) + MU_PAD * cap.sum()); shear = SF * (Fh + Mz / rh) / Fcap          # friction utilisation (<=1 passes)
        res["holds"] = dict(n=n, tip_SF_at_capacity=float(sf_h[eh]), tip_edge=eh, req_pull_per_fastener_N=float(req[er]), req_edge=er, lever_sum_m=lv[er],
                            cap_pull_N=float(cap.min()), req_shear_per_fastener_N=None if clamp_like else float(shear),
                            cap_lat_N=None if clamp_like else float(min(h["cap_lat"] for h in sh.holds)), slide_utilisation=float(shear) if clamp_like else None, worst=where[er])
        ok = sf_h[eh] >= SF and req[er] <= cap.min() and (shear <= 1.0 if clamp_like else shear <= min(h["cap_lat"] for h in sh.holds))
        res["holds"]["PASS"] = bool(ok)
    return res


def corner_holds(X, Y, inset, cp, cl):
    return [dict(x=sx * (X / 2 - inset), y=sy * (Y / 2 - inset), cap_pull=cp, cap_lat=cl) for sx in (-1, 1) for sy in (-1, 1)]


def designs(robot):
    """name -> factory(mu) -> Sheet.  Robots: 'fol' index 0 (and 'led' index 1 on the two-robot sheet; single-plate designs hold one robot at a time)."""
    d, P = {}, PLATE
    one = [dict(x=0.0, y=0.0, yaw=0.0)]
    pl = lambda holds: (lambda mu: Sheet(P["X"], P["Y"], P["t"], P["mass"], one, robot, (), holds, mu))
    rear2 = lambda cap: [dict(x=-P["X"] / 2 + 0.02, y=y, cap_pull=cap, cap_lat=MU_PAD * cap, clamp=True) for y in (-0.08, 0.08)]
    d["A0 plate 250, free-standing"] = pl([])
    d["A1 plate + 2 rear spring clamps (61 N)"] = pl(rear2(CAP["spring_clamp"]))
    d["A2 plate + 2 rear C-clamps (500 N)"] = pl(rear2(CAP["cclamp"]))
    d["A3 plate + 4 corner wood screws #8"] = pl(corner_holds(P["X"], P["Y"], 0.02, CAP["screw_pull"], CAP["screw_shear"]))
    d["A4 plate + 4 corner M4 inserts"] = pl(corner_holds(P["X"], P["Y"], 0.02, CAP["m4_insert"], CAP["m4_insert"]))
    front = [dict(x=P["X"] / 2 - 0.045, y=0.0, yaw=0.0)]                  # print-kit placement: pan axis 45 mm from the front edge of the plate
    d["A3f plate (pan 45 mm from front edge) + 4 corner wood screws #8"] = lambda mu: Sheet(P["X"], P["Y"], P["t"], P["mass"], front, robot, (), corner_holds(P["X"], P["Y"], 0.02, CAP["screw_pull"], CAP["screw_shear"]), mu)
    d["A4f plate (pan 45 mm from front edge) + 4 corner M4 inserts"] = lambda mu: Sheet(P["X"], P["Y"], P["t"], P["mass"], front, robot, (), corner_holds(P["X"], P["Y"], 0.02, CAP["m4_insert"], CAP["m4_insert"]), mu)
    for (Xd, Yw, nm, two) in ((0.6, 0.6, "600x600", False), (0.9, 0.6, "900x600", True)):         # Xd = depth along the arm, Yw = width
        m_sheet = PLY18 * Xd * Yw; xf = -Xd / 2 + PAN_FROM_REAR
        robs = [dict(x=xf, y=0.0, yaw=0.0)] + ([dict(x=-xf, y=0.0, yaw=np.pi)] if two else [])
        extra = [(xf + 0.07 + BOARD_SIDE / 2, 0.0, 0.02, BOARD_MASS)]
        rear = [dict(x=-Xd / 2 + 0.02, y=y, cap_pull=CAP["cclamp"], cap_lat=MU_PAD * CAP["cclamp"], clamp=True) for y in (-Yw / 2 + 0.1, Yw / 2 - 0.1)]
        both = rear + [dict(x=Xd / 2 - 0.02, y=y, cap_pull=CAP["cclamp"], cap_lat=MU_PAD * CAP["cclamp"], clamp=True) for y in (-Yw / 2 + 0.1, Yw / 2 - 0.1)]
        corners = corner_holds(Xd, Yw, 0.03, CAP["screw_pull_sheet"], CAP["screw_shear"])
        mk = lambda holds, Xd=Xd, Yw=Yw, m_sheet=m_sheet, robs=robs, extra=extra: (lambda mu: Sheet(Xd, Yw, 0.018, m_sheet, robs, robot, extra, holds, mu))
        tag = "B" if not two else "C"
        d[f"{tag}0 sheet {nm}, free-standing"] = mk([])
        d[f"{tag}1 sheet {nm} + 2 rear C-clamps"] = mk(rear)
        if two:
            d[f"{tag}2 sheet {nm} + 4 end C-clamps (2 per short edge)"] = mk(both)
        d[f"{tag}3 sheet {nm} + 4 corner wood screws"] = mk(corners)
    return d


def combos(cases, two_robots):
    """[(label, SF, [(robot index, W), ...])] for one design."""
    f, l = cases["fol"], cases["led"]
    out = []
    if not two_robots:
        for k, (W, SF) in f.items():
            out.append((f"follower {k}", SF, [(0, W)]))
        for k, (W, SF) in l.items():
            out.append((f"leader {k}", SF, [(0, W)]))
    else:
        for k, (W, SF) in f.items():
            out.append((f"follower {k} + leader static", SF, [(0, W), (1, l["static"][0])]))
        for k in ("hand20N_all", "hand20N_Fz+", "hand20N_Fz-", "hand20N_lateral"):
            out.append((f"follower dyn_IK + leader {k}", SF_DYN, [(0, f["dyn_IK_torque_achievable"][0]), (1, l[k][0])]))
        out.append(("follower stall_fault + leader hand20N_all", SF_FAULT, [(0, f["stall_fault"][0]), (1, l["hand20N_all"][0])]))
        out.append(("follower static", SF_STATIC, [(0, f["static"][0])]))
    return out


def worst_moment_sample(cases):
    """sample with the largest horizontal moment about the plate-top point under O, over the operating dynamic and the fault sets."""
    best = (0.0, None)
    for k in ("dyn_IK_torque_achievable", "stall_fault"):
        W = cases["fol"][k][0]; Mt = W["M"] + np.cross([0, 0, -ZO[0]], W["F"]); m = np.hypot(Mt[:, 0], Mt[:, 1]); i = int(m.argmax())
        if m[i] > best[0]:
            best = (float(m[i]), (k, W["F"][i], W["M"][i], info_str(W["info"][i])))
    return best[1]


ZO = [0.0624]


def sheet_tilt(X, Y, t, m_sheet, xo, holds_x, holds_y, F, M, board=None, reach=0.71):
    """strip beam (width 100 mm, and 250 mm) along x and along y; tilt of the arm base (deg) and TCP error = tilt x reach."""
    Mt = M + np.cross([0, 0, -ZO[0]], F); out = {}
    for b in (0.10, 0.25):
        r = {}
        for ax, (L, Mb, ho, W) in {"x": (X, Mt[1], holds_x, Y), "y": (Y, -Mt[0], holds_y, X)}.items():
            ex = [(board[0], board[1], board[2] * b / W)] if (board and ax == "x") else ()
            r[ax] = sw.beam(F[2], Mb, xo if ax == "x" else 0.0, "ply18", b_eff=b, holds=ho, L=L, t=t, mass_total=m_sheet * b / W, extra=ex)
        tilt = float(np.hypot(r["x"]["tilt_deg"], r["y"]["tilt_deg"]))
        out[f"b{int(b*1000)}"] = dict(tilt_deg=tilt, tcp_error_mm=float(np.radians(tilt) * reach * 1e3), sigma_MPa=max(r["x"]["sigma_MPa"], r["y"]["sigma_MPa"]), sigma_allow_MPa=25.0,
                                      max_lift_mm=max(r["x"]["max_lift_mm"], r["y"]["max_lift_mm"]))
    return out


def stiffness(cases, robot):
    ZO[0] = robot["zO"]; name, F, M, desc = worst_moment_sample(cases); out = dict(sample=name, pose=desc, F=F.tolist(), M=M.tolist())
    screw = lambda x: [(-x, 2e6, 0.0), (x, 2e6, 0.0)]
    P = PLATE; out["plate_250_4screws"] = sheet_tilt(P["X"], P["Y"], P["t"], P["mass"], 0.0, screw(0.105), screw(0.105), F, M)
    out["plate_250_2rear_Cclamps_500N"] = sheet_tilt(P["X"], P["Y"], P["t"], P["mass"], 0.0, [(-0.105, 1e5, 250.0)] * 2, [(-0.08, 1e5, 250.0), (0.08, 1e5, 250.0)], F, M)
    for Xd, nm in ((0.6, "600x600"), (0.9, "900x600")):
        xf = -Xd / 2 + PAN_FROM_REAR; xb = xf + 0.07 + BOARD_SIDE / 2
        board = (xb - BOARD_SIDE / 2, xb + BOARD_SIDE / 2, BOARD_MASS * G)
        out[f"sheet_{nm}_4screws"] = sheet_tilt(Xd, 0.6, 0.018, PLY18 * Xd * 0.6, xf, screw(Xd / 2 - 0.03), screw(0.27), F, M, board)
        out[f"sheet_{nm}_free"] = sheet_tilt(Xd, 0.6, 0.018, PLY18 * Xd * 0.6, xf, [], [], F, M, board)
    return out


def size_sweep(cases, robot):
    out = []
    for Xd in np.arange(0.4, 1.31, 0.1):
        Yw = 0.6; xf = -Xd / 2 + PAN_FROM_REAR
        sh = Sheet(Xd, Yw, 0.018, PLY18 * Xd * Yw, [dict(x=xf, y=0.0, yaw=0.0)], robot, [(xf + 0.07 + BOARD_SIDE / 2, 0.0, 0.02, BOARD_MASS)], [], 0.3)
        row = dict(depth_m=float(Xd), mass_kg=float(sh.mass))
        for k in ("dyn_IK_torque_achievable", "stall_fault"):
            r = assess(sh, [(0, cases["fol"][k][0])], cases["fol"][k][1]); row[k] = dict(tip=r["free"]["tip_SF"], slide=r["free"]["slide_SF"])
        out.append(row)
    return out


def analyse():
    cases, robot, D = load_cases(); R = {"far_reach_mm": float(D["far_reach_mm"]), "CAP": CAP, "designs": {}}
    for name, mk in designs(robot).items():
        two = name.startswith("C")
        R["designs"][name] = {}
        for mun, mu in (("mu0.3", 0.3), ("mu0.5", 0.5)):
            sh = mk(mu); rows = {}
            for label, SF, combo in combos(cases, two):
                rows[label] = assess(sh, combo, SF)
            R["designs"][name][mun] = rows
            if mun == "mu0.3":
                print(f"== {name}  (sheet mass {sh.mass:.2f} kg, total weight on table {sh.Wtot/G:.2f} kg)")
                for label, r in rows.items():
                    h = r.get("holds")
                    print(f"   {label:46s} free tip {r['free']['tip_SF']:6.2f} ({r['free']['tip_edge']}) slide {r['free']['slide_SF']:5.2f} {'PASS' if r['free']['PASS'] else 'FAIL'}"
                          + (f" | holds SF@cap {h['tip_SF_at_capacity']:6.2f} req/fastener {h['req_pull_per_fastener_N']:6.0f} N (cap {h['cap_pull_N']:.0f}) shear {h['req_shear_per_fastener_N'] if h['req_shear_per_fastener_N'] is None else round(h['req_shear_per_fastener_N'])} {'PASS' if h['PASS'] else 'FAIL'}" if h else ""))
    return R



def cell(r, kind):
    """-> (text, ok) for a result row."""
    if kind == "free":
        v = min(r["free"]["tip_SF"], r["free"]["slide_SF"]); return (f"SF {min(v, 99):.2f}", r["free"]["PASS"])
    h = r["holds"]
    if h["req_shear_per_fastener_N"] is None:
        return (f"{h['req_pull_per_fastener_N']:.0f}/{h['cap_pull_N']:.0f} N", h["PASS"])
    return (f"{h['req_pull_per_fastener_N']:.0f}/{h['cap_pull_N']:.0f} N", h["PASS"])


def slide():
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, FancyArrowPatch
    R = json.load(open(OUT / "stability_fix_u140_f150.json")); Dn = R["designs"]
    ink, red, grn, blu, gry = "#1f2933", "#c8553d", "#2f7d4f", "#2a6f97", "#8d99a6"
    fig = plt.figure(figsize=(13.33, 7.5), dpi=120); fig.patch.set_facecolor("white")
    fig.text(0.03, 0.955, "Base stability of the long arm (+140/+150): the 250 mm plate must be held down at its 4 corners", fontsize=17, weight="bold", color=ink)
    fig.text(0.03, 0.918, "Free body: only external forces on robot + plate. Hold-down value = required pull per fastener at SF 2 (1.5 fault) / allowable capacity.", fontsize=10.5, color=gry)
    # ---- free body diagram (side view)
    ax = fig.add_axes([0.02, 0.50, 0.55, 0.40]); ax.set_xlim(-0.35, 1.0); ax.set_ylim(-0.12, 0.62); ax.set_aspect("equal"); ax.axis("off")
    ax.add_patch(Rectangle((-1, -0.12), 2.5, 0.10, color="#e9e3d6")); ax.text(0.80, -0.095, "table / bench board", fontsize=8, color=gry)
    ax.add_patch(Rectangle((-0.125, -0.012), 0.25, 0.012, color="#caa56a")); ax.text(-0.125, 0.012, "plate 250 x 12", fontsize=8, color=ink)
    ax.add_patch(Rectangle((-0.04, 0.0), 0.08, 0.06, color=gry))
    O = np.array([0.0, 0.062]); e = np.array([0.30, 0.30]); w = np.array([0.55, 0.07])
    ax.plot([O[0], e[0], w[0]], [O[1], e[1], w[1]], "-o", color=ink, lw=4, ms=7); ax.text(w[0] + 0.02, w[1] + 0.02, "TCP", fontsize=9)
    def arrow(p, q, c, lab, dx=0.0, dy=0.0, ha="left"):
        ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=13, color=c, lw=1.8)); ax.text(q[0] + dx, q[1] + dy, lab, color=c, fontsize=8.5, ha=ha)
    arrow((e[0], e[1]), (e[0], e[1] - 0.10), ink, "arm + payload weight 7 N", 0.02, 0.07)
    arrow((w[0], w[1] - 0.12), (w[0], w[1] - 0.01), red, "F_tcp (stall <= 2.94 N.m,\nblocked TCP / hand 20 N)", 0.02, -0.07)
    arrow((-0.125, 0.0), (-0.125, 0.14), blu, "R_rear (screw)", -0.01, 0.01, "right"); arrow((0.105, 0.0), (0.105, -0.0), blu, "", 0, 0)
    arrow((0.105, 0.14), (0.105, 0.0), blu, "R_front (screw)", 0.01, 0.07)
    ax.add_patch(FancyArrowPatch((-0.20, -0.1), (-0.20, -0.1), color=blu))
    arrow((0.0, -0.075), (0.0, -0.014), grn, "table normal N + friction f", 0.03, -0.045)
    ax.annotate("", xy=(-0.125, 0.19), xytext=(0.105, 0.19), arrowprops=dict(arrowstyle="<->", color=gry)); ax.text(-0.01, 0.20, "lever 230 mm", fontsize=8.5, color=gry, ha="center")
    fig.text(0.62, 0.84, "Wrench of the arm on the base at the pan axis O:\n  F_a (N), M_a (N.m).\nLifts the plate about the REAR edge when the\nTCP pushes on the board / hand pulls up;\ntips it about the FRONT edge when the arm\nhangs out. Plate weight is only 4.4 N, so 2 rear\nclamps (lever 20 mm) cannot hold: R x lever\nmust supply 7-30 N.m. Corner hold-downs have\na 230 mm lever: <= 72 N per screw.", fontsize=9.5, va="top", color=ink)
    # ---- table 1 : single robot
    A = [("A0 plate\nfree-standing", "A0 plate 250, free-standing", "free"), ("A2 plate +\n2 rear C-clamps", "A2 plate + 2 rear C-clamps (500 N)", "h"),
         ("A3 plate +\n4 corner #8 screws", "A3 plate + 4 corner wood screws #8", "h"), ("A4 plate +\n4 corner M4 inserts", "A4 plate + 4 corner M4 inserts", "h"),
         ("B0 600x600 sheet\nfree-standing", "B0 sheet 600x600, free-standing", "free"), ("B1 sheet +\n2 rear C-clamps", "B1 sheet 600x600 + 2 rear C-clamps", "h"),
         ("B3 sheet +\n4 corner screws", "B3 sheet 600x600 + 4 corner wood screws", "h")]
    rows = ["follower static", "follower dyn_IK_torque_achievable", "follower dyn_stall_bound", "follower stall_fault", "follower stall_collision", "leader static", "leader hand20N_all"]
    names = ["follower static far reach (SF 2)", "follower operating dynamics, torque-capped (2)", "follower stall-bound accel. (2)", "follower blocked TCP / fault (1.5)", "follower collision stall (2)", "leader static (2)", "leader 20 N hand pull (2)"]
    ax2 = fig.add_axes([0.285, 0.085, 0.70, 0.38]); ax2.axis("off")
    tb = [[cell(Dn[d]["mu0.3"][r], k)[0] for _, d, k in A] for r in rows]
    ok = [[cell(Dn[d]["mu0.3"][r], k)[1] for _, d, k in A] for r in rows]
    t = ax2.table(cellText=tb, rowLabels=names, colLabels=[a[0] for a in A], loc="center", cellLoc="center"); t.auto_set_font_size(False); t.set_fontsize(8.6); t.scale(1, 1.7)
    for (i, jc), c in t.get_celld().items():
        if i == 0:
            c.set_facecolor("#e8edf2"); c.set_text_props(weight="bold", fontsize=8)
        elif jc >= 0:
            c.set_facecolor("#dcefe2" if ok[i - 1][jc] else "#f6d9d2")
        c.set_edgecolor("white")
    fig.text(0.03, 0.045, "Two robots facing on one 900x600x18 sheet (5.8 kg + 1.5 kg board): free-standing fails (SF 0.55-0.93);\n2 rear clamps fail (679 N > 500 N); 4 end clamps or 4 corner screws pass (<= 38 N per fastener).",
             fontsize=9, color=ink)
    fig.text(0.03, 0.008, "Assumed capacities: #8 screw 250 N pull / 250 N shear (18 mm in pine), M4 insert 600 N, C-clamp 500 N hand-tight, mu 0.3. Cells: required pull per fastener / capacity, or free-standing SF.\nFull pose grid; each robot's worst sample per edge (conservative). Green = passes SF 2 (1.5 fault).", fontsize=7.8, color=gry)
    fig.savefig(OUT / "slide_stability_fix.png"); plt.close(fig)


if __name__ == "__main__":
    if "--dump" in sys.argv:
        dump(quick="--quick" in sys.argv)
    if "--slide" in sys.argv:
        slide()
    if "--analyse" in sys.argv:
        R = analyse(); OUT.mkdir(parents=True, exist_ok=True)
        cases, robot, D = load_cases(); R["stiffness"] = stiffness(cases, robot); R["size_sweep"] = size_sweep(cases, robot)
        for k, v in R["stiffness"].items():
            if isinstance(v, dict) and "b100" in v:
                print(f"  tilt {k:34s} b100 {v['b100']['tilt_deg']:.3f} deg ({v['b100']['tcp_error_mm']:.2f} mm, {v['b100']['sigma_MPa']:.1f} MPa)  b250 {v['b250']['tilt_deg']:.3f} deg ({v['b250']['tcp_error_mm']:.2f} mm)")
        for r in R["size_sweep"]:
            print(f"  depth {r['depth_m']:.1f} m mass {r['mass_kg']:.1f} kg  dyn tip {r['dyn_IK_torque_achievable']['tip']:.2f} slide {r['dyn_IK_torque_achievable']['slide']:.2f} | fault tip {r['stall_fault']['tip']:.2f} slide {r['stall_fault']['slide']:.2f}")
        json.dump(R, open(OUT / "stability_fix_u140_f150.json", "w"), indent=1, default=float)
