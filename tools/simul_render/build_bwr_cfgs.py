"""Build the 8-board lean B-wood take (rail-aware planner sims BwR_p0..7 in sim8): config JSONs per 450-frame chunk. Plays every board whose sim ok;
boards that failed stay static and are listed on stdout so the caption/description can say so."""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(__file__))
import make_cfg as m
R = os.environ.get("SIMUL_RENDER_OUT", os.path.expanduser("~/.cache/claude-scratch/render"))
VMAX, AMAX = 0.07, 0.4
J = json.load(open(f"{m.REPO}/hardware/simul_rail/layout_Bwood_lean.json"))
bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
ORDER = [0, 4, 1, 5, 6, 2, 7, 3]          # by x along the beam: r1_0, r2_0, r1_1, r2_1, r2_2, r1_2, r2_3, r1_3


def tp(d, v=VMAX, a=AMAX):
    ta = v / a
    return 2 * ta + (d - v * ta) / v if d >= v * ta else 2 * math.sqrt(d / a)


plies, skipped, t, cur, sched, xs = [], [], 0.0, None, [], []
for b in ORDER:
    f = f"{R}/sim8/BwR_p{b}.json"
    if not os.path.exists(f):
        skipped.append((b, "no sim")); continue
    j = json.load(open(f))
    if not j["ok"]:
        skipped.append((b, j["why"][:90])); continue
    x0 = bds[b]["centre_x"]
    plies.append((b, f"BwR_p{b}", float(x0)))
    xm = x0 / 1000
    if cur is not None and abs(xm - cur) > 1e-6:
        d = abs(xm - cur); T = tp(d)
        sched.append([round(t - 0.2, 2), "track"])
        if d < 0.8 and T > 1.6:
            xs.append((cur + xm) / 2); sched.append([round(t + T * 0.5, 2), f"hop{len(xs) - 1}"])
        t += T + 0.4; sched.append([round(t, 2), "follow"])
    tl = dict((k, v) for k, v in j["timeline"]); T = j["frames"] * j["frame_dt"]
    g, pr = tl.get("grasped", T * 0.4), tl.get("pressed", T * 0.7)
    sched += [[round(t + g - 2.0, 2), "grip"], [round(t + pr + 1.2, 2), "rail"]]
    t += T + 0.6
    cur = xm + float(j.get("rail_range", [0, 0])[1] if abs(j.get("rail_range", [0, 0])[1]) >= abs(j.get("rail_range", [0, 0])[0]) else j.get("rail_range", [0, 0])[0]) * 0 
    # the carriage's real end position comes from the sim's rail array; use it
    import numpy as np
    cur = xm + float(np.load(f"{R}/sim8/BwR_p{b}.npz")["rail"][-1])
t += 0.8; total = t; nfr = int(total * 25)
sched = [e for e in sched if e[0] > 4.0] + [[0.0, "wide"], [4.0, "follow"], [round(total - 4.0, 1), "wheels"]]
sched.sort(key=lambda e: e[0])
cfg = m.lean_anim_cfg(plies, f"{R}/bwr_", speed=1.0, frames=[1, nfr], total=total, sim="sim8")
sh = cfg["shots"]; x0 = plies[0][2] / 1000
sh["wide"] = dict(eye=[x0 - 0.5, -1.5, 1.35], target=[x0 + 0.9, 0.60, 0.80], eye_end=[x0 + 0.1, -1.1, 1.2], target_end=[x0 + 0.2, 0.60, 0.84], duration=4.0, lens=28)
sh["follow"] = dict(eye=[0.55, -0.45, 1.15], target=[0.05, 0.62, 0.85], follow=1.0, lens=40, fstop=5.6)
sh["track"] = dict(eye=[0.85, 0.10, 0.98], target=[0.0, 0.61, 0.84], follow=1.0, lens=34, fstop=5.6)
sh["rail"] = dict(eye=[-1.0, 0.68, 0.87], target=[0.6, 0.62, 0.82], follow=1.0, lens=26, fstop=8.0)
sh["grip"] = dict(grip=True, goff=[0.26, 0.14, 0.15], gtoff=[0.0, 0.0, -0.03], lens=55, fstop=4.0)
sh["wheels"] = dict(eye=[-0.45, 0.68, 0.80], target=[-0.18, 0.62, 0.788], follow=1.0, lens=40, fstop=11.0)
for k, xm in enumerate(xs):
    sh[f"hop{k}"] = dict(eye=[xm, -1.40, 1.10], target=[xm, 0.60, 0.80], lens=26, fstop=8.0)
cfg.update(vmax=VMAX, amax=AMAX, total_s=total, shot_schedule=sched)
step = 450; chunks = [(i, 1 + i * step, min(nfr, (i + 1) * step)) for i in range((nfr + step - 1) // step)]
for i, a, b in chunks:
    c = dict(cfg); c["frames"] = [a, b]; c["out"] = f"{R}/bwr_c{i}_"; json.dump(c, open(f"{R}/cfg_bwr_c{i}.json", "w"))
print("TOTAL", round(total, 1), "s", nfr, "frames", len(chunks), "chunks; played boards:", [p[0] for p in plies], "skipped:", skipped)
json.dump(dict(total=total, nfr=nfr, chunks=chunks, played=[p[0] for p in plies], skipped=skipped), open(f"{R}/bwr_meta.json", "w"))
