"""Run the platform red team: candidate table, mu sweep, rocking on 3 feet, ballast position, minimum ballast / footprint, desk system, hand / bump / cable.
python rt2_platform_run.py -> results/antitip_redteam2/platform.json + platform_*.png"""
import sys, json
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rt2_platform import *
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

C = cases()
FAULT = ("30 N push, servo-limited", "rest pose + 30 N pushes", "blocked TCP stall", "collision stall")
R = {}
cand = dict(depth=0.80, width=0.80, ballast=20.0, bpos="corners", inset=0.04)

def row(S, C=C):
    out = {}
    for k, v in evaluate(S, C).items():
        out[k] = {a: (None if (isinstance(b, float) and not np.isfinite(b)) else (round(b, 3) if isinstance(b, float) else b)) for a, b in v.items()}
        out[k]["margin"] = round(min(margin(v), 999.0), 3)
    return out

# ---- 1. candidate vs feet mu (rigid ground), ws and envelope
R["candidate"] = dict(spec=cand, total_kg=None, by_mu={})
for mu in (0.3, 0.4, 0.5, 0.8):
    S = platform(mu=mu, **cand); R["candidate"]["total_kg"] = round(S.total_kg, 1); R["candidate"]["by_mu"][str(mu)] = row(S)
    dec = {k: round(S.decoupled(c["F"], c["M"], c["tag"]) / c["SF"], 2) for k, c in C.items() if c["kind"] in ("touch", "fault")}
    R["candidate"]["by_mu"][str(mu)]["_decoupled_slide_margin(design-agent style)"] = dec
print("candidate", R["candidate"]["total_kg"], "kg; margin (lambda/target) by case at mu 0.4:")
for k, v in R["candidate"]["by_mu"]["0.4"].items():
    if not k.startswith("_"): print(f"   {k:34s} tip {v['tip']} slide {v['slide']} target {v['target']} margin {v['margin']}")

# ---- 2. rocking on 3 feet (plywood not flat on the desk): drop each foot, worst
R["three_feet"] = {}
for n in C:
    if C[n]["kind"] == "operating": continue
    lam = []
    for f in range(4):
        S = platform(mu=0.4, drop_foot=f, **cand); t, s_, e = S.lam(C[n]["F"], C[n]["M"]); lam.append((t, s_))
    R["three_feet"][n] = dict(worst_tip=round(min(x[0] for x in lam), 2), worst_slide=round(min(x[1] for x in lam), 2), target=C[n]["SF"], margin=round(min(min(x[0], x[1]) for x in lam) / C[n]["SF"], 2))
print("3-foot rocking (one foot floating), margins:", {k: v["margin"] for k, v in R["three_feet"].items()})

# ---- 3. support at the outer edge of the 40 mm feet vs the feet centres; inset
R["foot_edge"] = {}
for fe in (0.0, 0.02):
    S = platform(mu=0.4, foot_edge=fe, **cand); r = row(S); R["foot_edge"][str(fe)] = {k: v["margin"] for k, v in r.items() if "env" in k or "rest" in k}

# ---- 4. ballast position (20 kg) : corners (4 x 5 kg), centre, front pair, rear pair; worst fault margin (tip only and slide), ws and env
R["ballast_position"] = {}
for nm, bp in (("corners 4x5kg", "corners"), ("centre", "centre"), ("front pair", 1.0), ("rear pair", -1.0), ("mid-front pair (x=+0.5)", 0.5)):
    S = platform(mu=0.4, ballast=20.0, bpos=bp, depth=0.8, width=0.8)
    r = evaluate(S, C)
    fk = [k for k in r if C[k]["kind"] == "fault"]
    R["ballast_position"][nm] = dict(
        worst_tip_margin_env=round(min(r[k]["tip"] / r[k]["target"] for k in fk if "ws]" not in k and "UNLIMITED" not in k), 2),
        worst_tip_margin_ws=round(min(r[k]["tip"] / r[k]["target"] for k in fk if "env" not in k), 2),
        worst_slide_margin=round(min(r[k]["slide"] / r[k]["target"] for k in fk), 2))
    print("ballast", nm, R["ballast_position"][nm])

# ballast x-position sweep (two bags at x = f * (depth/2 - 60 mm), 20 kg), worst fault margin env and ws
R["ballast_x_sweep"] = {}
for f in np.linspace(-1, 1, 9):
    S = platform(mu=0.4, ballast=20.0, bpos=float(f)); rr = evaluate(S, C)
    fk = [k for k in rr if C[k]["kind"] == "fault"]
    R["ballast_x_sweep"][f"{f:+.2f}"] = dict(tip_env=round(min(rr[k]["tip"] / rr[k]["target"] for k in fk if "ws]" not in k and "UNLIMITED" not in k), 2), tip_ws=round(min(rr[k]["tip"] / rr[k]["target"] for k in fk if "env" not in k), 2))
print("ballast x sweep", R["ballast_x_sweep"])

# ---- 5. minimum ballast / footprint at feet mu 0.3 .. 0.8 for the fault cases, ws and envelope
FA = ("fault",)
sets = {"WS (TCP<=250 mm), servo-limited 30 N": [k for k, c in C.items() if c["kind"] == "fault" and "env" not in k and "UNLIMITED" not in k],
        "ENV (any pose), servo-limited": [k for k, c in C.items() if c["kind"] == "fault" and "ws" not in k and "UNLIMITED" not in k and "rest" not in k] + ["rest pose + 30 N pushes"],
        "WS with UNLIMITED 30 N push": [k for k, c in C.items() if c["kind"] == "fault" and "env" not in k]}
def minb(keys, **kw):
    Cs = {k: C[k] for k in keys}
    def ok(b):
        S = platform(ballast=b, **kw); return min(margin(v) for v in evaluate(S, Cs).values()) >= 1.0
    if ok(0.0): return 0.0
    if not ok(400.0): return None
    lo, hi = 0.0, 400.0
    for _ in range(30):
        mid = 0.5 * (lo + hi); hi, lo = (mid, lo) if ok(mid) else (hi, mid)
    return round(hi, 1)
R["min_ballast_kg"] = {}
for sname, keys in sets.items():
    for (d, w) in ((0.8, 0.8), (0.7, 0.7), (0.6, 0.6), (0.72, 0.8), (0.9, 0.9)):
        for mu in (0.3, 0.4, 0.5, 0.8):
            R["min_ballast_kg"][f"{sname} | {int(d*1000)}x{int(w*1000)} | mu {mu}"] = minb(keys, depth=d, width=w, mu=mu, bpos="corners", inset=0.04 if d >= 0.7 else 0.03)
    print(sname, {k.split('|', 1)[1]: v for k, v in R["min_ballast_kg"].items() if k.startswith(sname) and "mu 0.4" in k})
# which cases bind at mu 0.4 for the candidate-size platform, no ballast / candidate
R["binding_cases_mu0.4"] = {}
for b in (0.0, 10.0, 20.0):
    S = platform(ballast=b, mu=0.4, **{k: v for k, v in cand.items() if k != "ballast"}); r = evaluate(S, C)
    R["binding_cases_mu0.4"][f"ballast {b}"] = sorted([(k, round(margin(v), 2)) for k, v in r.items() if C[k]["kind"] != "operating"], key=lambda t: t[1])[:4]

# ---- 6. desk system (free desk on a floor): candidate and ballast needed
R["desk"] = {}
for md in (15.0, 30.0):
    for legs_d in (0.5, 0.7):
        for muf in (0.15, 0.3, 0.5):
            dk = dict(kg=md, mu_floor=muf, legs_depth=legs_d, legs_width=1.1, top_z=0.74)
            S = platform(mu=0.4, desk=dk, **cand); r = evaluate(S, C)
            fault = [k for k in r if C[k]["kind"] in ("touch", "fault")]
            bind = min(fault, key=lambda k: margin(r[k]))
            R["desk"][f"desk {md} kg legs {legs_d} floor mu {muf}"] = dict(worst_margin=round(margin(r[bind]), 2), binding=bind, floor_slide=round(r[bind]["slide"], 2), desk_tip=round(r[bind]["tip"], 2),
                                                                      min_ballast_ws=None)
            keys = [k for k in sets["WS (TCP<=250 mm), servo-limited 30 N"]]
            def ok(b):
                S2 = platform(mu=0.4, desk=dk, **{**cand, "ballast": b}); return min(margin(v) for v in evaluate(S2, {k: C[k] for k in keys}).values()) >= 1.0
            if ok(0.0): mb = 0.0
            elif not ok(150.0): mb = None
            else:
                lo, hi = 0.0, 150.0
                for _ in range(25):
                    mid = 0.5 * (lo + hi); hi, lo = (mid, lo) if ok(mid) else (hi, mid)
                mb = round(hi, 1)
            R["desk"][f"desk {md} kg legs {legs_d} floor mu {muf}"]["min_ballast_ws"] = mb
            print(f"desk {md:4.0f} kg legs {legs_d} floor mu {muf}: worst margin {margin(r[bind]):.2f} ({bind}); min ballast ws {mb}")

# ---- 7. hand leaning / lifting, 60 kg person, cable drag
Rf = REST["F"][:1]; Mf = REST["M"][:1]
def ext_margin(S, Fx, pos, SF):
    F = Rf + np.array([Fx]); M = Mf + np.cross(np.array(pos) - S.pan, Fx)[None, :]
    t, s_, e = S.lam(F, M); return t / SF, s_ / SF
def perim(S_depth, S_width, z, n=40):
    pts = []
    for t in np.linspace(0, 1, n, endpoint=False):
        p = t * 4
        if p < 1: pts.append((S_depth / 2, -S_width / 2 + p * S_width))
        elif p < 2: pts.append((S_depth / 2 - (p - 1) * S_depth, S_width / 2))
        elif p < 3: pts.append((-S_depth / 2, S_width / 2 - (p - 2) * S_width))
        else: pts.append((-S_depth / 2 + (p - 3) * S_depth, -S_width / 2))
    return [(x, y, z) for x, y in pts]
R["hand_bump_cable"] = {}
for label, desk in (("rigid ground", None), ("15 kg desk, floor mu 0.3, legs 0.5 x 1.1", dict(kg=15.0, mu_floor=0.3, legs_depth=0.5, legs_width=1.1, top_z=0.74))):
    S = platform(mu=0.4, desk=desk, **cand); ztop = (0.74 if desk else 0.0) + FOOT_H + T_PLY
    out = {}
    for nm, fz in (("hand leans 50 N down at the edge", -50.0), ("hand lifts 50 N up at the edge", 50.0), ("hand leans 200 N down", -200.0), ("person leans 600 N down at the edge", -600.0)):
        mm = min(min(ext_margin(S, np.array([0, 0, fz]), p, 1.5)[0] for p in perim(0.8, 0.8, ztop)), 999)
        out[nm] = round(mm, 2)
    # horizontal bump: force threshold to slide / tip at heights above the platform top
    Wn = S.W
    thr = {}
    for h in (0.02, 0.1, 0.3):
        best = np.inf
        for ang in np.linspace(0, 2 * np.pi, 16, endpoint=False):
            u = np.array([np.cos(ang), np.sin(ang), 0.0]); lo, hi = 0.0, 5000.0
            for _ in range(30):
                mid = 0.5 * (lo + hi); t, s_ = ext_margin(S, mid * u, (0.4 * np.cos(ang) * 0.99, 0.4 * np.sin(ang) * 0.99, ztop + h), 1.0)
                if min(t, s_) >= 1.0: lo = mid
                else: hi = mid
            best = min(best, lo)
        thr[f"force to tip/slide the whole system at {int(h*1000)} mm above the platform top (N)"] = round(best)
    out.update(thr)
    S0 = platform(mu=0.4, **cand)
    out["slide force of the platform on its feet (N) mu 0.4"] = round(0.4 * S0.W)
    for v in (0.5, 1.0):
        out[f"60 kg person at {v} m/s fully stopped by friction on the platform: slide distance (mm), mu 0.4"] = round(0.5 * 60 * v * v / (0.4 * S0.W) * 1000)
    out["cable drag 5 N at the base: margin (lambda/1.5)"] = round(ext_margin(S, np.array([5.0, 0, 0]), S.pan, 1.5)[1], 2)
    R["hand_bump_cable"][label] = out
    print(label, out)

# ---- 8. working-set height threshold sensitivity (0.25 / 0.30 / 0.35 m), candidate at mu 0.4
R["ws_height"] = {}
for z in (0.25, 0.30, 0.35, 0.80):
    Cz = cases(z); S = platform(mu=0.4, **cand); r = evaluate(S, Cz)
    R["ws_height"][str(z)] = {k: round(margin(v), 2) for k, v in r.items() if "[ws]" in k or z == 0.80 and "[env]" in k}
json.dump(R, open(RES / "platform.json", "w"), indent=1, default=lambda o: None if (isinstance(o, float) and not np.isfinite(o)) else float(o))

# ---- plots
mus = [0.3, 0.4, 0.5, 0.8]
fig, ax = plt.subplots(1, 2, figsize=(13, 5.2))
cols = {"30 N push, servo-limited [env]": "#1b6ca8", "blocked TCP stall [env]": "#c0392b", "30 N push, UNLIMITED [ws]": "#8e44ad", "collision stall [env] strict SF 2": "#d68910", "rest pose + 30 N pushes": "#27ae60"}
for k, col in cols.items():
    ax[0].plot(mus, [R["candidate"]["by_mu"][str(m)][k]["margin"] for m in mus], "o-", color=col, label=k)
ax[0].axhline(1.0, color="k", ls="--", lw=1); ax[0].set_xlabel("rubber feet friction mu"); ax[0].set_ylabel("margin = lambda / target SF  (>= 1 passes)")
ax[0].set_title("800x800x18 ply + 20 kg corners (30.6 kg), rigid ground"); ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)
for d, ls in ((0.9, ":"), (0.8, "-"), (0.7, "--"), (0.6, "-.")):
    for sname, col in (("ENV (any pose), servo-limited", "#c0392b"), ("WS with UNLIMITED 30 N push", "#8e44ad")):
        ys = [R["min_ballast_kg"][f"{sname} | {int(d*1000)}x{int(d*1000)} | mu {m}"] for m in mus]
        ax[1].plot(mus, [np.nan if v is None else v for v in ys], ls, marker="o", color=col, label=f"{sname.split(',')[0]} {int(d*1000)}^2")
ax[1].axhline(20, color="grey", lw=1); ax[1].set_xlabel("feet friction mu"); ax[1].set_ylabel("minimum ballast (kg) for margin >= 1 on every fault case")
ax[1].set_title("minimum ballast vs mu and footprint (fault set, corners)"); ax[1].legend(fontsize=7, ncol=2); ax[1].grid(alpha=.3)
plt.tight_layout(); plt.savefig(RES / "platform_candidate.png", dpi=130); plt.close()
print("saved")
