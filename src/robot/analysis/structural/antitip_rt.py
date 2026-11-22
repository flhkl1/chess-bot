"""Red-team follow-up (issue #61, PR #66): working-set loads, desk-as-ground, free-standing platform, clamp preload, base joint, leader reachable loads.
  python antitip_rt.py        -> results/structural/stability/antitip_rt.json
Working set (software rule 'no upright poses outside transit'): TCP height <= WORK_Z above the plate top at the moment a load acts; the folded rest pose is inside it.
The envelope (any pose, incl. the old upright tower) is reported next to it."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                 # noqa: E402
import stability_fix as sf                   # noqa: E402
import antitip_designs as dsg                # noqa: E402
from antitip_data import NPZ2, EXT           # noqa: E402
from common import RESULTS, SCRATCH          # noqa: E402

OUT = RESULTS / "stability"
WORK_Z = 0.25                                # m: TCP height limit of the board-work set (pieces are carried at ~0.2 m, trays / clock below 0.1 m)
G = 9.81
CACHE = SCRATCH / "antitip_rt_ws.npz"


def tcp_heights(arm, info):
    q = info[:, :4]; key = np.round(q, 3); u, inv = np.unique(key, axis=0, return_inverse=True)
    z = np.zeros(len(u))
    for i, qq in enumerate(u):
        arm.eval(qq); z[i] = arm.d.site_xpos[arm.sid][2]
    return z[inv.ravel()]


def build_ws():
    """working-set datasets: follower stall / human 30 N (filter of the stored ones), leader hand 6 / 10 / 30 N (recomputed in the set)."""
    Z = np.load(NPZ2, allow_pickle=True); fol, led = sw.Arm(0.06, ext=EXT), sw.Arm(0.0, ext=EXT); D = {}
    for tag in ("fol_stall06", "fol_human30", "led_hand30", "led_yank90"):
        z = Z[f"{tag}_tcp"][:, 2] if f"{tag}_tcp" in Z.files else tcp_heights(fol, Z[f"{tag}_info"])
        D[f"{tag}_ws"] = z <= WORK_Z
    Qs = sw.filter_poses(fol, sw.pose_grid((9, 9, 9, 7))); U = sw.sphere(162)
    Qw = np.array([q for q in Qs if (fol.eval(q) and fol.d.site_xpos[fol.sid][2] <= WORK_Z)])
    sw.RMIN = 0.06
    for f in (6.0, 10.0):
        W = sw.hand_data(led, Qw, U, f); D[f"led_hand{int(f)}_F"], D[f"led_hand{int(f)}_M"], D[f"led_hand{int(f)}_info"] = W["F"], W["M"], W["info"]
    sw.RMIN = 0.15
    np.savez_compressed(CACHE, **D)
    return D


def sets():
    """-> (follower dict, leader dict) of (W, SF, label) with the working-set filter applied; envelope cases are kept with an 'env' tag."""
    fol0, led0, robot, Z = dsg.cases()
    D = np.load(CACHE, allow_pickle=True) if CACHE.exists() else build_ws()
    sub = lambda W, m: {k: v[m] for k, v in W.items()}
    fol, led = {}, {}
    for cn in ("static", "operating e7-e5", "operating AlphaZero"):
        fol[cn] = fol0[cn]
    for cn, tag in (("blocked TCP / stall (fault)", "fol_stall06"), ("collision stall", "fol_stall06"), ("human 30 N push/pull", "fol_human30")):
        W, SFt = fol0[cn]; fol[cn + " [work set]"] = (sub(W, D[tag + "_ws"]), SFt); fol[cn + " [envelope]"] = (W, SFt)
    led["static"] = led0["static"]
    for f in (6, 10):
        led[f"hand {f} N [work set]"] = (dict(F=D[f"led_hand{f}_F"], M=D[f"led_hand{f}_M"], info=D[f"led_hand{f}_info"]), 2.0)
    W, SFt = led0["hand 30 N"]; led["hand 30 N [work set]"] = (sub(W, D["led_hand30_ws"]), SFt); led["hand 30 N [envelope]"] = (W, SFt)
    W, SFt = led0["yank 90 N peak"]; led["yank 90 N [envelope, not reachable: yoke breaks at ~6 N]"] = (W, SFt)
    return fol, led, robot, Z


MDF = 750.0 * 0.018                          # kg/m2, 18 mm MDF
DESK_TOP = dict(depth=0.75, width=1.20, legs_depth=0.50, legs_width=1.10, z_top=0.74)
POLE = dict(mass=0.6, x=0.230, y=-0.165, z=0.45)     # camera agent: pole base 230 mm right / 165 mm behind the pan axis, COM 0.45 m up (estimate)


def ws_combos(fol, led, two=False):
    """list of (label, SF, [(robot index, W)]) for the load sets used in the red-team follow-up."""
    out = []
    if not two:
        for cn, (W, SFt) in fol.items():
            out.append((f"follower: {cn}", SFt, [(0, W)]))
        for cn, (W, SFt) in led.items():
            out.append((f"leader: {cn}", SFt, [(0, W)]))
    else:
        L = led["hand 10 N [work set]"][0]
        out += [("fol e7-e5 + led hand 10 N", 2.0, [(0, fol["operating e7-e5"][0]), (1, L)]),
                ("fol stall [ws] + led hand 10 N", 1.5, [(0, fol["blocked TCP / stall (fault) [work set]"][0]), (1, L)]),
                ("fol human 30 N [ws] + led hand 10 N", 2.0, [(0, fol["human 30 N push/pull [work set]"][0]), (1, L)]),
                ("fol stall [ws] + led hand 30 N [ws] (both worst)", 1.5, [(0, fol["blocked TCP / stall (fault) [work set]"][0]), (1, led["hand 30 N [work set]"][0])]),
                ("fol stall [env] + led hand 30 N [env]", 1.5, [(0, fol["blocked TCP / stall (fault) [envelope]"][0]), (1, led["hand 30 N [envelope]"][0])])]
    return out


def verdict(r, kind):
    if kind == "free":
        return r["free"]["PASS"], f"SF {min(r['free']['tip_SF'], r['free']['slide_SF'], 99):.2f}"
    h = r["holds"]; slide = h["slide_utilisation"] if h["slide_utilisation"] is not None else (h["req_shear_per_fastener_N"] / h["cap_lat_N"])
    return h["PASS"], f"{h['req_pull_per_fastener_N']:.0f}/{h['cap_pull_N']:.0f} N, slide {slide:.2f}"


def run_sets(sh, combos, kind):
    rows = {}
    for label, SFt, cb in combos:
        r = sf.assess(sh, cb, SFt); ok, txt = verdict(r, kind); rows[label] = dict(PASS=bool(ok), text=txt, SF_target=SFt)
    return rows


def sheet_v2(robot, depth, two, holds_fn, mu, pole_on_sheet=False, mass_per_m2=dsg.sf.PLY18):
    """single robot: pan axis 75 mm from the rear edge; two robots: depth 850 (pan axes 682 apart); 800 mm wide; lateral robot offset -100 mm."""
    Yw = 0.80; xf = -depth / 2 + 0.075
    robs = [dict(x=xf, y=-0.10, yaw=0.0)] + ([dict(x=-xf, y=-0.10, yaw=np.pi)] if two else [])
    extra = [(xf + dsg.GAP + dsg.BOARD / 2, -0.10, 0.02, sf.BOARD_MASS)]
    if pole_on_sheet:
        extra.append((xf - POLE["y"] * -1 * 0 + POLE["y"], -0.10 + POLE["x"], POLE["z"], POLE["mass"]))
    sh = sf.Sheet(depth, Yw, 0.018, mass_per_m2 * depth * Yw, robs, robot, extra, holds_fn(depth, Yw), mu)
    return sh


def clamps(cap, lat_mu=0.3, hook=False, inset=0.05, ys=(-0.25, 0.25)):
    def f(X, Y):
        return [dict(x=x, y=y, cap_pull=cap, cap_lat=(cap if hook else lat_mu * cap), clamp=not hook) for x in (-X / 2 + inset, X / 2 - inset) for y in ys]
    return f


def desk_system(robot, two, platform_X, platform_mass, mu_floor, m_desk, ballast=0.0, pole=False):
    """support = the desk legs on the floor (0.50 x 1.10 m rectangle); the platform / sheet (rigid with the desk through clamps or feet) carries the robot(s), board and ballast."""
    dk = DESK_TOP; top = 0.018 + 0.03                        # platform thickness + desk top thickness
    xf = -platform_X / 2 + 0.075
    robs = [dict(x=xf, y=-0.10, yaw=0.0)] + ([dict(x=-xf, y=-0.10, yaw=np.pi)] if two else [])
    extra = [(xf + dsg.GAP + dsg.BOARD / 2, -0.10, 0.02, sf.BOARD_MASS), (0.0, 0.0, -0.05, 0.7 * m_desk), (0.0, 0.0, -0.40, 0.3 * m_desk), (0.0, 0.0, -0.009, platform_mass)]
    if ballast > 0:
        extra += [(sx * (platform_X / 2 - 0.05), sy * 0.35, 0.05, ballast / 4) for sx in (-1, 1) for sy in (-1, 1)]
    if pole:
        extra.append((xf + POLE["y"], -0.10 + POLE["x"], POLE["z"], POLE["mass"]))
    sh = sf.Sheet(dk["legs_depth"], dk["legs_width"], dk["z_top"] + 0.018, 1e-6, robs, robot, extra, [], mu_floor)
    return sh


def min_ballast(robot, combos, platform_X, platform_mass, mu_floor, m_desk, two, pole=False):
    def ok(b):
        sh = desk_system(robot, two, platform_X, platform_mass, mu_floor, m_desk, b, pole)
        return all(sf.assess(sh, cb, SFt)["free"]["PASS"] for _, SFt, cb in combos)
    if ok(0.0):
        return 0.0
    lo, hi = 0.0, 150.0
    if not ok(hi):
        return None
    for _ in range(25):
        mid = 0.5 * (lo + hi); hi, lo = (mid, lo) if ok(mid) else (hi, mid)
    return hi


def run():
    fol, led, robot, Z = sets(); R = {}
    com1 = ws_combos(fol, led); com2 = ws_combos(fol, led, two=True)
    envelope = lambda lab: "[envelope" in lab or "envelope" in lab
    def summarize(rows, name):
        core = {k: v for k, v in rows.items() if "[envelope" not in k and "not reachable" not in k}
        bad = [k for k, v in core.items() if not v["PASS"]]; env_bad = [k for k, v in rows.items() if k not in core and not v["PASS"]]
        print(f"  {name:70s} work-set cases {'PASS all' if not bad else 'FAIL ' + str(len(bad)) + '/' + str(len(core))}; envelope/fault-only cases failing: {len(env_bad)}", [b[:34] for b in bad][:3])
        R[name] = rows
    print("== finding 1: plate on a FIXED workbench top (4 corner hold-downs, work-set loads, envelope separately)")
    P = sf.PLATE
    for nm, cap in (("through-bolt M4 + washer + nut / T-nut flange under, 1000 N", 1000.0), ("#10x50 screws into a solid bench top, 450 N", 450.0), ("#8x45 screws, 250 N", 250.0)):
        sh = dsg.plate(robot, sf.corner_holds(P["X"], P["Y"], 0.02, cap, cap)); summarize(run_sets(sh, com1, "h"), f"A plate + 4 corners {nm}")
    print("== finding 1b: the same plate on a LOOSE board (free sheet), 300x300 / 600x400 / 800x800 ply 18")
    for X, Y in ((0.30, 0.30), (0.60, 0.40), (0.80, 0.80)):
        sh = sf.Sheet(X, Y, 0.018, sf.PLY18 * X * Y, [dict(x=X / 2 - 0.045 - 0.0 if X < 0.4 else 0.0, y=0.0, yaw=0.0)], robot, (), [], 0.3)
        summarize(run_sets(sh, [c for c in com1 if "yank" not in c[0]], "free"), f"loose board {X*1e3:.0f}x{Y*1e3:.0f}")
    print("== findings 2, 3, 7: sheet v2 (pan axis 75 mm from the rear edge, robot bolted on) with clamps, friction mu sheet-desk, clamp preload")
    for depth, two in ((0.72, False), (0.85, False), (0.85, True)):
        for mu in (0.15, 0.3):
            for cap in (100.0, 200.0):
                sh = sheet_v2(robot, depth, two, clamps(cap), mu, pole_on_sheet=(depth == 0.85 and not two))
                summarize(run_sets(sh, com2 if two else com1, "h"), f"sheet {depth*1e3:.0f}x800 {'2 robots' if two else '1 robot'}{' +pole' if depth == 0.85 and not two else ''}, mu {mu}, clamp {cap:.0f} N")
        sh = sheet_v2(robot, depth, two, clamps(800.0, hook=True), 0.15, pole_on_sheet=(depth == 0.85 and not two))
        summarize(run_sets(sh, com2 if two else com1, "h"), f"sheet {depth*1e3:.0f}x800 {'2 robots' if two else '1 robot'} + 4 hooks/positive stops (800 N), mu 0.15")
    print("== sheet front clamps only / rear clamps only (desk against a wall)")
    for ends in ("front", "rear"):
        def hf(X, Y, ends=ends):
            xs = (X / 2 - 0.05,) if ends == "front" else (-X / 2 + 0.05,)
            return [dict(x=x, y=y, cap_pull=200.0, cap_lat=60.0, clamp=True) for x in xs for y in (-0.25, 0.25)]
        sh = sheet_v2(robot, 0.72, False, hf, 0.3); summarize(run_sets(sh, com1, "h"), f"sheet 720x800 {ends} clamps only (2 x 200 N)")
    print("== finding 6: FREE-STANDING platform (18 mm MDF) on rubber feet, mu 0.8, no clamps, on a rigid ground")
    for depth, two, pole in ((0.72, False, False), (0.85, False, True), (0.85, True, False)):
        sh = sheet_v2(robot, depth, two, lambda X, Y: [], 0.8, pole_on_sheet=pole, mass_per_m2=MDF)
        summarize(run_sets(sh, com2 if two else com1, "free"), f"platform MDF {depth*1e3:.0f}x800 {'2 robots' if two else '1 robot'}{' +pole' if pole else ''}, feet mu 0.8 ({sh.mass:.1f} kg)")
    print("== finding 5: the desk is the ground. Desk-on-floor tipping / sliding with the clamped sheet or the heavy platform (work-set loads), ballast needed")
    R["desk"] = {}
    for two, X, pm, nm in ((False, 0.72, sf.PLY18 * 0.72 * 0.8, "1 robot sheet 720x800"), (True, 0.85, sf.PLY18 * 0.85 * 0.8, "2 robots sheet 850x800")):
        cb = com2 if two else com1; cb = [c for c in cb if "[env" not in c[0] and "envelope" not in c[0] and "not reachable" not in c[0]]
        for mu in (0.15, 0.3, 0.5):
            row = []
            for md in (10.0, 15.0, 20.0, 30.0):
                b = min_ballast(robot, cb, X, pm, mu, md, two); row.append((md, b))
            R["desk"][f"{nm} floor mu {mu}"] = row
            print(f"  {nm:26s} floor mu {mu}: ballast on the platform needed for desk mass " + ", ".join(f"{m:.0f} kg -> {('>150' if b is None else f'{b:.1f}')} kg" for m, b in row))
    json.dump(R, open(OUT / "antitip_rt.json", "w"), indent=1, default=float)


if __name__ == "__main__" and "--run" in sys.argv:
    run()
elif __name__ == "__main__":
    build_ws() if "--rebuild" in sys.argv or not CACHE.exists() else None
    fol, led, robot, Z = sets()
    for nm, d in (("follower", fol), ("leader", led)):
        for cn, (W, SFt) in d.items():
            Fh = np.hypot(W["F"][:, 0], W["F"][:, 1]).max(); Mh = np.hypot(W["M"][:, 0], W["M"][:, 1]).max()
            print(f"{nm:9s} {cn:60s} n={len(W['F']):7d} max Fh {Fh:5.1f} N  max |M_xy| about the pan axis {Mh:5.1f} N.m")
