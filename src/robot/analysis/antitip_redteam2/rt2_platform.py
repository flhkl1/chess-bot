"""Claim B: heavy free-standing platform (own support model).  Rigid platform on 4 rubber feet (support rectangle through the foot CENTRES, conservative), optionally
standing on a desk that is itself free on the floor (the 'desk system': legs rectangle, floor friction).  Arm wrench scaled by lambda (arm gravity included, as in the design
agent's SF definition); platform weights not scaled.  SF = max lambda such that (tip) the centre of pressure stays inside the support rectangle and (slide) |F_h| + |Mz|/r <= mu N.
  python rt2_platform.py   -> results/antitip_redteam2/platform.json , platform_*.png
"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rt2_common import SCR, RES, G

A = np.load("/tmp/claude-1000/structural/antitip_u140_f150.npz", allow_pickle=True)
WS = np.load("/tmp/claude-1000/structural/antitip_rt_ws.npz", allow_pickle=True)
X = np.load(SCR / "rt2_w.npz", allow_pickle=True)
REST = np.load(SCR / "rest_wrench.npz")
O_BODY = np.array([0.0388353, 0.0, 0.0624])          # pan point in the arm body frame (m); only z (height) matters, x offset is the pan axis
ZO_PLATE = 0.0648 + 0.012                             # pan point above the platform top: base-frame table offset 2.4 mm + 62.4 mm + the 12 mm plate under the base
FOOT_H = 0.006
T_PLY = 0.018


def cases(work_z=0.25):
    """name -> dict(F (n,3) N, M (n,3) N.m about the pan point in the arm body frame (x = arm direction at pan 0), SF, kind) for the working set and the envelope."""
    tcp = A["fol_human30_tcp"][:, 2]; ws_h = tcp <= work_z; ws_s = A["fol_stall06_tcp"][:, 2] <= work_z
    c = {}
    def put(k, F, M, SF, kind):
        c[k] = dict(F=np.asarray(F), M=np.asarray(M), SF=SF, kind=kind, tag=f"{k}@{work_z}")
    put("rest pose static", REST["F"][:1], REST["M"][:1], 2.0, "operating")
    put("operating e7-e5", A["e7e5_F"], A["e7e5_M"], 2.0, "operating")
    put("operating AlphaZero", np.vstack([A["az_robot0_F"], A["az_robot1_F"]]), np.vstack([A["az_robot0_M"], A["az_robot1_M"]]), 2.0, "operating")
    put("10 N touch [ws]", X["F10"][ws_h], X["M10"][ws_h], 2.0, "touch")
    put("10 N touch [env]", X["F10"], X["M10"], 2.0, "touch")
    put("30 N push, servo-limited [ws]", A["fol_human30_F"][ws_h], A["fol_human30_M"][ws_h], 1.5, "fault")
    put("30 N push, servo-limited [env]", A["fol_human30_F"], A["fol_human30_M"], 1.5, "fault")
    put("30 N push, UNLIMITED [ws]", X["F30u"][ws_h], X["M30u"][ws_h], 1.5, "fault")
    put("rest pose + 30 N pushes", REST["F"], REST["M"], 1.5, "fault")
    put("blocked TCP stall [ws]", A["fol_stall06_F"][ws_s], A["fol_stall06_M"][ws_s], 1.5, "fault")
    put("blocked TCP stall [env]", A["fol_stall06_F"], A["fol_stall06_M"], 1.5, "fault")
    put("collision stall [ws]", A["fol_stall06_F"][ws_s], A["fol_stall06_M"][ws_s], 1.5, "fault")
    put("collision stall [env]", A["fol_stall06_F"], A["fol_stall06_M"], 1.5, "fault")
    put("collision stall [ws] strict SF 2", A["fol_stall06_F"][ws_s], A["fol_stall06_M"][ws_s], 2.0, "strict")
    put("collision stall [env] strict SF 2", A["fol_stall06_F"], A["fol_stall06_M"], 2.0, "strict")
    return c


class System:
    """masses [(x, y, z, kg)] in a frame whose origin is on the ground plane (z = 0); support = convex polygon given as CCW vertices (feet centres);
    pan point at (xo, yo, zo).  r_fric = effective radius that turns the pan torque Mz into a friction force demand."""
    def __init__(self, masses, poly, mu, pan_xyz, r_fric=0.5):
        self.m = np.array(masses, float); self.poly = np.array(poly, float); self.mu = mu; self.pan = np.array(pan_xyz, float); self.r = r_fric
        self.W = self.m[:, 3].sum() * G
        self.sx = (self.m[:, 0] * self.m[:, 3]).sum() * G; self.sy = (self.m[:, 1] * self.m[:, 3]).sum() * G
        P = self.poly; E = np.roll(P, -1, axis=0) - P
        n = np.stack([E[:, 1], -E[:, 0]], axis=1); n /= np.linalg.norm(n, axis=1)[:, None]      # outward normals of a CCW polygon
        self.n = n; self.d = (n * P).sum(1)

    _cache = {}

    def coefs(self, F, M, tag=None):
        """worst-case coefficients over the samples; independent of the masses (ballast), only of the support polygon, the pan point and mu:
        tip: lambda_e = rhs_e / c_e with c_e = max over samples of (a . n_e + d_e Fz);  slide: lambda_s = mu W / c_s,  c_s = max over samples of (demand + mu Fz)."""
        key = (tag, tuple(np.round(self.poly, 4).ravel()), tuple(np.round(self.pan, 4)), self.mu, self.r)
        if tag is not None and key in System._cache: return System._cache[key]
        r = self.pan
        Mo = M + np.cross(r, F)
        a = np.stack([Mo[:, 1], -Mo[:, 0]], axis=1); Fz = F[:, 2]
        ce = np.array([(a @ self.n[k] + self.d[k] * Fz).max() for k in range(len(self.n))])
        Mc = M[:, 2] + r[0] * F[:, 1] - r[1] * F[:, 0]
        dem = np.hypot(np.hypot(F[:, 0], F[:, 1]), Mc / self.r)
        cs = (dem + self.mu * Fz).max()
        up = max(Fz.max(), 0.0)
        Fh = np.hypot(F[:, 0], F[:, 1]).max(); Mz = np.abs(M[:, 2]).max()
        out = (ce, float(cs), float(up), float(Fh + Mz / self.r + self.mu * up))
        if tag is not None: System._cache[key] = out
        return out

    def lam(self, F, M, tag=None):
        """-> (lambda_tip, lambda_slide, edge index of the tip minimum): the largest factor on the arm wrench (F, M about the pan point) before the CoP leaves the polygon (or
        the platform lifts off: N <= 0) / the feet slide (limit ellipse in force and torque about the platform centre)."""
        ce, cs, up, cdec = self.coefs(F, M, tag)
        rhs = np.array([self.d[k] * self.W - (self.n[k][0] * self.sx + self.n[k][1] * self.sy) for k in range(len(self.n))])
        lam_e = np.where(ce > 1e-12, rhs / np.maximum(ce, 1e-12), np.inf)
        lam_up = self.W / up if up > 1e-12 else np.inf
        k = int(np.argmin(lam_e)); t = min(float(lam_e[k]), lam_up)
        s_ = self.mu * self.W / cs if cs > 1e-12 else np.inf
        self.last_decoupled = self.mu * self.W / cdec
        return t, float(s_), k

    def decoupled(self, F, M, tag=None):
        """the design agent's sliding bound: independent maxima of F_h, |M_z| and uplift (conservative): lam (Fh + Mz/r + mu Fup) <= mu W"""
        return self.mu * self.W / self.coefs(F, M, tag)[3]


def rect(hx, hy, cx=0.0, cy=0.0):
    return [(cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy), (cx - hx, cy - hy)]   # CCW


def platform(depth=0.80, width=0.80, ballast=20.0, bpos="corners", mu=0.4, inset=0.04, xr_from_rear=0.09, yr=0.0, plate_kg=0.45, board_kg=1.5, ply=680.0,
             desk=None, bal_inset=0.06, foot_edge=0.0, drop_foot=None, arm_kg=0.0):
    """free-standing platform on rigid ground (desk=None) or on a desk (dict kg, mu_floor, legs_depth, legs_width, top_z).  Platform frame: x toward the board, y left, origin at the
    platform centre; the pan axis at xr_from_rear from the rear edge.  foot_edge = extra support beyond the foot centres (0 = centres, conservative; 0.02 = outer edge of 40 mm feet).
    drop_foot = index 0..3 of a foot that is NOT in contact (rocking on 3 feet: the plywood is not flat to the desk)."""
    ply_kg = ply * T_PLY * depth * width
    z0 = 0.0 if desk is None else desk["top_z"]
    top = z0 + FOOT_H + T_PLY
    xo = -depth / 2 + xr_from_rear
    masses = [(0, 0, z0 + FOOT_H + T_PLY / 2, ply_kg), (xo, yr, top + 0.036, 0.147 + plate_kg), (xo, yr, top + 0.15, arm_kg), (xo + 0.113 + 0.23, yr, top + 0.02, board_kg)]
    if bpos == "corners":
        masses += [(sx * (depth / 2 - bal_inset), sy * (width / 2 - bal_inset), top + 0.05, ballast / 4) for sx in (-1, 1) for sy in (-1, 1)]
    elif bpos == "centre":
        masses += [(0, 0, top + 0.05, ballast)]
    elif isinstance(bpos, (int, float)):       # two bags on the front/rear corners: x = bpos * (depth/2 - bal_inset) (+1 front, -1 rear), y = +-(width/2 - bal_inset)
        masses += [(bpos * (depth / 2 - bal_inset), sy * (width / 2 - bal_inset), top + 0.05, ballast / 2) for sy in (-1, 1)]
    hx, hy = depth / 2 - inset + foot_edge, width / 2 - inset + foot_edge
    pan = (xo, yr, top + ZO_PLATE)
    poly = rect(hx, hy)
    if drop_foot is not None:
        poly = [p for i, p in enumerate(poly) if i != drop_foot]
    S = System(masses, poly, mu, pan)
    S.total_kg = S.W / G
    S.platform_only = S
    if desk is not None:
        m2 = masses + [(0, 0, dk_z - 0.03, 0.7 * desk["kg"]) for dk_z in [desk["top_z"]]] + [(0, 0, 0.35, 0.3 * desk["kg"])]
        S = System(m2, rect(desk["legs_depth"] / 2, desk["legs_width"] / 2), desk["mu_floor"], pan)
        S.platform_only = platform(depth=depth, width=width, ballast=ballast, bpos=bpos, mu=mu, inset=inset, xr_from_rear=xr_from_rear, yr=yr, plate_kg=plate_kg, board_kg=board_kg, ply=ply, desk=None, bal_inset=bal_inset, foot_edge=foot_edge, drop_foot=drop_foot, arm_kg=arm_kg); S.total_kg = S.W / G
    return S


def evaluate(S, C):
    out = {}
    for k, c in C.items():
        t, s, e = S.lam(c["F"], c["M"], tag=c["tag"])
        row = dict(tip=t, slide=s, target=c["SF"], edge=e)
        if S.platform_only is not S:                       # desk system: also the platform alone on the desk top (rigid desk)
            t2, s2, e2 = S.platform_only.lam(c["F"], c["M"], tag=c["tag"]); row.update(tip_platform=t2, slide_platform=s2)
        out[k] = row
    return out


def margin(row):
    """min over the checks of lambda / target (>= 1 passes)"""
    return min(row["tip"], row["slide"], row.get("tip_platform", np.inf), row.get("slide_platform", np.inf)) / row["target"]


def worst(res, kinds=("fault",), C=None, which=None):
    ks = [k for k in res if C[k]["kind"] in kinds and (which is None or which in k)]
    return min(margin(res[k]) for k in ks), ks


def min_ballast(C, kinds, which=None, hi=300.0, **kw):
    """smallest ballast (kg) so that every case of the given kinds / set (ws or env) has margin >= 1; None if not reachable."""
    def ok(b):
        S = platform(ballast=b, **kw); return worst(evaluate(S, {k: v for k, v in C.items() if v["kind"] in kinds and (which is None or which in k)}), kinds, C, which)[0] >= 1.0
    if ok(0.0): return 0.0
    if not ok(hi): return None
    lo, h = 0.0, hi
    for _ in range(30):
        mid = 0.5 * (lo + h); h, lo = (mid, lo) if ok(mid) else (h, mid)
    return h
