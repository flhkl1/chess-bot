"""Candidate fixes for the tipping problem (issue #61) at the final long arm (+140/+150), quasi-static wrench model (stability_fix.Sheet), follower AND leader.
  python antitip_designs.py        -> results/structural/stability/antitip_designs.json + printed table
Candidates, smallest change first:
  K0 plate free-standing; K1 operating limits only (reach / servo torque cap); K2 ballast on the plate; K3 clamps (2 rear; 4 at a desk corner);
  K4 4 corner wood screws / M4 inserts (plate 250 x 12); K5 portable: ONE sheet per robot (700 x 800 x 18) with 4 desk-edge clamps / hooks;
  K6 portable: shared two-robot sheet (800 x 800 x 18) with 4 edge clamps / hooks; K7 lighter links (scaled arm wrench).
Load cases: static (full joint-limit grid incl. the far-reach pose), operating (e7-e5 and the AlphaZero trace, inverse dynamics), IK-limit and stall-bound
accelerations, blocked TCP (servo stall, any direction, TCP >= 60 mm from the pan axis), human 30 N on the follower, leader static / 30 N hand / 90 N yank."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_fix as sf                       # noqa: E402
from antitip_data import NPZ2                    # noqa: E402
from common import RESULTS                       # noqa: E402

OUT = RESULTS / "stability"
SF_OP, SF_FAULT, SF_YANK = 2.0, 1.5, 1.5
PAN_FRONT = 0.045
GAP = 0.113                       # pan axis to the playing area (layout.recommended_gap, 51 mm border)
PAN_EDGE = 0.052                  # pan axis in from the rear edge of a sheet
BOARD = 456.0e-3
HOOK = 800.0                      # N: printed / ply hook under the desk edge (assumed strength)


def cases():
    c, robot, D = sf.load_cases(); Z = np.load(NPZ2, allow_pickle=True)
    g = lambda t: dict(F=Z[t + "_F"], M=Z[t + "_M"], info=np.zeros((len(Z[t + "_F"]), 8)))
    gi = lambda t: dict(F=Z[t + "_F"], M=Z[t + "_M"], info=Z[t + "_info"])
    fol = {"static": (c["fol"]["static"][0], 2.0), "operating e7-e5": (g("e7e5"), 2.0), "operating AlphaZero": (g("az_robot0"), 2.0),
           "IK-limit accel (AMAX, torque-capped)": (c["fol"]["dyn_IK_torque_achievable"][0], 2.0), "stall-bound accel": (c["fol"]["dyn_stall_bound"][0], 2.0),
           "blocked TCP / stall (fault)": (gi("fol_stall06"), 1.5), "collision stall": (gi("fol_stall06"), 2.0), "human 30 N push/pull": (gi("fol_human30"), 2.0)}
    led = {"static": (c["led"]["static"][0], 2.0), "hand 30 N": (gi("led_hand30"), 2.0), "yank 90 N peak": (gi("led_yank90"), 1.5)}
    return fol, led, robot, Z


def worst_row(sh, W, SF):
    r = sf.assess(sh, [(0, W)], SF)
    return r


def summarize(r, kind):
    if kind == "free" or "holds" not in r:
        return dict(SF=min(r["free"]["tip_SF"], r["free"]["slide_SF"]), tip=r["free"]["tip_SF"], slide=r["free"]["slide_SF"], PASS=r["free"]["PASS"])
    h = r["holds"]
    return dict(req=h["req_pull_per_fastener_N"], cap=h["cap_pull_N"], shear=h["req_shear_per_fastener_N"], cap_lat=h["cap_lat_N"], SF_at_cap=h["tip_SF_at_capacity"], util=h["slide_utilisation"], PASS=h["PASS"])


def plate(robot, holds=(), mu=0.3, mass=0.45, ballast=None):
    P = sf.PLATE; sh = sf.Sheet(P["X"], P["Y"], P["t"], mass, [dict(x=P["X"] / 2 - PAN_FRONT, y=0.0, yaw=0.0)], robot, (), list(holds), mu)
    if ballast:
        sh.masses += [(x, y, 0.0, m) for x, y, m in ballast]; sh.Wtot = sum(m[3] for m in sh.masses) * sf.G
    return sh


def corners(inset, cp, cl, X=0.25, Y=0.25):
    return sf.corner_holds(X, Y, inset, cp, cl)


def sheet(robot, two, holds, mu=0.3, lateral=-0.10):
    """single-robot 700 x 800 or two-robot 800 x 800 x 18 mm ply sheet; board + pieces + clock 1.5 kg; robots offset laterally (trays / clock on the +x side of the board)."""
    Xd, Yw = (0.80, 0.80) if two else (0.70, 0.80)
    xf = -Xd / 2 + PAN_EDGE
    robs = [dict(x=xf, y=lateral, yaw=0.0)] + ([dict(x=-xf, y=lateral, yaw=np.pi)] if two else [])
    extra = [(xf + GAP + BOARD / 2, lateral, 0.02, sf.BOARD_MASS)]
    return sf.Sheet(Xd, Yw, 0.018, sf.PLY18 * Xd * Yw, robs, robot, extra, holds, mu), Xd, Yw


def edge_pads(Xd, Yw, cap, lat, hook=False, ys=(-0.25, 0.25), inset=0.02, ends="both"):
    h = []
    xs = {"both": (-Xd / 2 + inset, Xd / 2 - inset), "rear": (-Xd / 2 + inset,)}[ends]
    for x in xs:
        for y in ys:
            h.append(dict(x=x, y=y, cap_pull=cap, cap_lat=lat, clamp=not hook))
    return h


def ballast_mass(robot, fol, led, mu=0.3, where="corners"):
    """smallest total ballast (kg) on the free plate that passes every case (tipping and sliding): bisection."""
    def ok(m):
        P = sf.PLATE; pts = ([(sx * 0.105, sy * 0.105, m / 4) for sx in (-1, 1) for sy in (-1, 1)] if where == "corners" else [(0.0, 0.0, m)])
        sh = plate(robot, (), mu, ballast=pts)
        return all(sf.assess(sh, [(0, W)], SF)["free"]["PASS"] for d in (fol, led) for W, SF in d.values())
    lo, hi = 0.0, 200.0
    if not ok(hi):
        return None
    for _ in range(30):
        mid = 0.5 * (lo + hi); hi, lo = (mid, lo) if ok(mid) else (hi, mid)
    return hi


def run():
    fol, led, robot, Z = cases(); R = {"plates": {}, "sheets": {}, "ballast": {}, "limits": {}}
    print("== plate 250x250x12, pan axis 45 mm from the front edge")
    designs = {"K0 free-standing": ([], "free"),
               "K3a 2 rear spring clamps (61 N)": ([dict(x=-0.105, y=y, cap_pull=30.5, cap_lat=9.0, clamp=True) for y in (-0.08, 0.08)], "h"),
               "K3b 2 rear C-clamps (500 N)": ([dict(x=-0.105, y=y, cap_pull=500.0, cap_lat=150.0, clamp=True) for y in (-0.08, 0.08)], "h"),
               "K3c desk corner: 2 rear + 2 side C-clamps (500 N)": ([dict(x=-0.105, y=y, cap_pull=500.0, cap_lat=150.0, clamp=True) for y in (-0.08, 0.08)] +
                                                                    [dict(x=x, y=0.105, cap_pull=500.0, cap_lat=150.0, clamp=True) for x in (-0.08, 0.08)], "h"),
               "K4a 4 corner #8 wood screws": (corners(0.02, sf.CAP["screw_pull"], sf.CAP["screw_shear"]), "h"),
               "K4b 4 corner M4 inserts": (corners(0.02, sf.CAP["m4_insert"], sf.CAP["m4_insert"]), "h"),
               "K4c 4 corner #10 x 50 screws (30 mm thread, assumed 450 N)": (corners(0.02, 450.0, 400.0), "h"),
               "K4d 6 #8 screws (corners + front/rear midpoints)": (corners(0.02, sf.CAP["screw_pull"], sf.CAP["screw_shear"]) + [dict(x=sx * 0.105, y=0.0, cap_pull=sf.CAP["screw_pull"], cap_lat=sf.CAP["screw_shear"]) for sx in (-1, 1)], "h")}
    for dn, (holds, kind) in designs.items():
        R["plates"][dn] = {}
        for arm, d in (("follower", fol), ("leader", led)):
            for cn, (W, SFt) in d.items():
                R["plates"][dn][f"{arm}: {cn}"] = dict(SF_target=SFt, **summarize(sf.assess(plate(robot, holds), [(0, W)], SFt), kind))
        rows = R["plates"][dn]; bad = [k for k, v in rows.items() if not v["PASS"]]
        print(f"  {dn:55s} {'PASS all' if not bad else 'FAIL: ' + str(len(bad)) + ' of ' + str(len(rows))}", "" if kind == "free" else f"max req/fastener {max(v['req'] for v in rows.values()):.0f} N (cap {next(iter(rows.values()))['cap']:.0f})")
    for where in ("corners", "center"):
        R["ballast"][where] = dict(mu0_3=ballast_mass(robot, fol, led, 0.3, where), mu0_5=ballast_mass(robot, fol, led, 0.5, where))
        print("  ballast kg", where, R["ballast"][where])
    print("== sheets (18 mm ply 600 kg/m3, board + pieces + clock 1.5 kg)")
    for two, nm in ((False, "single 700x800"), (True, "two-robot 800x800")):
        for hn, mk in (("free-standing", lambda X, Y: []), ("4 edge C-clamps 500 N", lambda X, Y: edge_pads(X, Y, 500.0, 150.0)),
                       ("2 rear C-clamps 500 N", lambda X, Y: edge_pads(X, Y, 500.0, 150.0, ends="rear")), ("4 edge hooks 800 N", lambda X, Y: edge_pads(X, Y, HOOK, HOOK, hook=True)),
                       ("4 corner screws 300 N", lambda X, Y: sf.corner_holds(X, Y, 0.03, sf.CAP["screw_pull_sheet"], sf.CAP["screw_shear"]))):
            sh0, X, Y = sheet(robot, two, [])
            sh, X, Y = sheet(robot, two, mk(X, Y))
            key = f"{nm} + {hn}"; R["sheets"][key] = {}
            if two:
                f, l = fol, led
                combos = [("follower operating AlphaZero + leader hand 30 N", 2.0, [(0, fol["operating AlphaZero"][0]), (1, led["hand 30 N"][0])]),
                          ("follower e7-e5 + leader hand 30 N", 2.0, [(0, fol["operating e7-e5"][0]), (1, led["hand 30 N"][0])]),
                          ("follower stall + leader hand 30 N (both worst)", 1.5, [(0, fol["blocked TCP / stall (fault)"][0]), (1, led["hand 30 N"][0])]),
                          ("follower human 30 N + leader yank 90 N", 1.5, [(0, fol["human 30 N push/pull"][0]), (1, led["yank 90 N peak"][0])]),
                          ("follower static + leader static", 2.0, [(0, fol["static"][0]), (1, led["static"][0])])]
            else:
                combos = [(f"follower: {cn}", SFt, [(0, W)]) for cn, (W, SFt) in fol.items()] + [(f"leader: {cn}", SFt, [(0, W)]) for cn, (W, SFt) in led.items()]
            for cn, SFt, cb in combos:
                R["sheets"][key][cn] = dict(SF_target=SFt, **summarize(sf.assess(sh, cb, SFt), "free" if not sh.holds else "h"))
            rows = R["sheets"][key]; bad = [k for k, v in rows.items() if not v["PASS"]]
            print(f"  {key:62s} mass {sh.mass:.1f} kg {'PASS all' if not bad else 'FAIL ' + str(len(bad)) + '/' + str(len(rows))}", "" if not sh.holds else f"max req {max(v['req'] for v in rows.values()):.0f} N cap {next(iter(rows.values()))['cap']:.0f}", [b[:28] for b in bad][:3])
    # sensitivity: pad inset when the sheet overhangs the desk, and a person pulling UP / pushing DOWN 30 N at the sheet edge
    R["inset_sweep"] = {}
    for two, nm in ((False, "single 700x800"), (True, "two-robot 800x800")):
        for inset in (0.02, 0.07, 0.12, 0.22):
            sh0, X, Y = sheet(robot, two, []); sh, X, Y = sheet(robot, two, edge_pads(X, Y, 500.0, 150.0, inset=inset))
            if two:
                cb = [(2.0, [(0, fol["operating AlphaZero"][0]), (1, led["hand 30 N"][0])]), (1.5, [(0, fol["blocked TCP / stall (fault)"][0]), (1, led["hand 30 N"][0])]), (1.5, [(0, fol["human 30 N push/pull"][0]), (1, led["yank 90 N peak"][0])])]
            else:
                cb = [(SFt, [(0, W)]) for d in (fol, led) for W, SFt in d.values()]
            rq = max(sf.assess(sh, c, SFt)["holds"]["req_pull_per_fastener_N"] for SFt, c in cb)
            R["inset_sweep"][f"{nm} inset {inset*1e3:.0f} mm"] = rq
            print(f"  pad inset {inset*1e3:3.0f} mm  {nm:18s} max required clamp pull {rq:5.0f} N (500 N hand-tight clamp)")
    R["edge_pull"] = {}
    for two, nm in ((False, "single 700x800"), (True, "two-robot 800x800")):
        for hn, mkh in (("free", lambda X, Y: []), ("4 edge C-clamps", lambda X, Y: edge_pads(X, Y, 500.0, 150.0))):
            sh0, X, Y = sheet(robot, two, []); sh, X, Y = sheet(robot, two, mkh(X, Y))
            worst = np.inf
            for px, py in [(sx * X / 2, sy * Y / 2) for sx in (-1, 0, 1) for sy in (-1, 0, 1) if (sx or sy)]:
                for fz in (30.0, -30.0):
                    W = dict(F=np.array([[0.0, 0.0, fz]]), M=np.zeros((1, 3)), info=np.zeros((1, 8)))
                    sh.robots = sh.robots + [dict(x=px, y=py, yaw=0.0)]
                    r = sf.assess(sh, [(len(sh.robots) - 1, W)], 2.0); sh.robots = sh.robots[:-1]
                    v = r["free"]["tip_SF"] if not sh.holds else r["holds"]["tip_SF_at_capacity"]
                    worst = min(worst, v)
            R["edge_pull"][f"{nm} {hn}"] = float(worst); print(f"  30 N up/down at any edge point: min tipping SF {worst:.2f}  ({nm}, {hn})")
    # operating limits only
    import stability_whole as sw
    from antitip_data import EXT
    fa = sw.Arm(0.06, ext=EXT); import kin
    A = kin.Arm(sf.sw.urdf_for(EXT)); best = None
    for r in range(150, 760, 10):
        q3 = kin.solve(A, float(r), 60.0, 60.0)
        if q3 is None:
            continue
        F, M, tau, p = fa.eval(np.array([0.0, *q3])); sh = plate(robot)
        s = sf.assess(sh, [(0, dict(F=F[None], M=M[None], info=np.zeros((1, 8))))], 2.0)["free"]["tip_SF"]
        R["limits"][r] = s
        if s >= 2.0:
            best = r
    R["limits"]["max_reach_mm_for_static_SF2"] = best
    print("== operating limits only: largest reach (pan axis to TCP, z 60 mm) with static SF >= 2 on the free plate:", best, "mm (far corner of a 57 mm board needs ~560 mm, far-reach pose 710 mm)")
    json.dump(R, open(OUT / "antitip_designs.json", "w"), indent=1, default=float)
    return R


if __name__ == "__main__":
    run()
