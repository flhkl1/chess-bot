"""feh deck for the on-scene metrology study: results/scene_metrology/feh/NN_name.png + captions/NN_name.txt.
python metrology_deck.py OUTDIR --evals A.json B.json ... [--cases CASEDIR] [--decisions D.json ...] [--syn S.json ...] [--wrist W.json ...] [--hires HIRES.json]
Slides are skipped when their data are missing. CPU only (matplotlib, cv2)."""
import glob
import json
import sys
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "src" / "robot"))
sys.path.insert(0, str(ROOT / "ik_chess"))
import metrology_report as MR  # noqa: E402

BLUE, ORANGE, GREEN, GREY, RED, PURPLE = "#2563eb", "#ea580c", "#16a34a", "#6b7280", "#dc2626", "#7c3aed"
SIZE = (23, 13)
plt.rcParams.update({"font.size": 17, "axes.titlesize": 20, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 100,
                     "axes.grid": True, "grid.alpha": 0.25})
TYPE_NAMES = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}


def save(fig, out: Path, name, caption):
    out.mkdir(parents=True, exist_ok=True)
    (out / "captions").mkdir(exist_ok=True)
    fig.savefig(out / f"{name}.png", dpi=100)
    plt.close(fig)
    (out / "captions" / f"{name}.txt").write_text(caption.strip() + "\n")
    print("wrote", name, flush=True)


def load_evals(files):
    recs = []
    for f in files:
        for r in json.load(open(f)):
            if "types" in r:
                recs.append(r)
    return recs


# ------------------------------------------------------------------------------------------------------------------ slides
def slide_errors(recs, out):
    fig, axs = plt.subplots(2, 2, figsize=SIZE)
    T = {"height": {"K": 3.0}, "crown_radius": {"K": 1.0, "Q": 1.0}}
    for ax, d in zip(axs.ravel(), MR.DIMS):
        for k, t in enumerate("KQRBNP"):
            e = np.array([r["types"][t]["err"][d] for r in recs if t in r["types"]])
            if not len(e):
                continue
            ax.scatter(np.full(len(e), k) + np.random.default_rng(1).uniform(-0.18, 0.18, len(e)), e, s=55, color=BLUE, alpha=0.65, zorder=3)
            ax.plot([k - 0.3, k + 0.3], [np.median(np.abs(e))] * 2, color=GREEN, lw=4, zorder=4)
            ax.plot([k - 0.3, k + 0.3], [np.percentile(np.abs(e), 95)] * 2, color=ORANGE, lw=4, zorder=4)
            ax.plot([k - 0.3, k + 0.3], [-np.median(np.abs(e))] * 2, color=GREEN, lw=4, zorder=4)
            ax.plot([k - 0.3, k + 0.3], [-np.percentile(np.abs(e), 95)] * 2, color=ORANGE, lw=4, zorder=4)
            tg = T.get(d, {}).get(t)
            if tg:
                ax.plot([k - 0.4, k + 0.4], [tg, tg], color=RED, lw=2, ls="--", zorder=2)
                ax.plot([k - 0.4, k + 0.4], [-tg, -tg], color=RED, lw=2, ls="--", zorder=2)
        ax.axhline(0, color="k", lw=1)
        ax.set_xticks(range(6))
        ax.set_xticklabels([TYPE_NAMES[t] for t in "KQRBNP"])
        ax.set_title(d.replace("_", " ") + " error (estimate - truth), mm")
        ax.set_ylim(-16, 16)
    axs[0, 0].plot([], [], color=GREEN, lw=4, label="median |err|")
    axs[0, 0].plot([], [], color=ORANGE, lw=4, label="95th percentile |err|")
    axs[0, 0].plot([], [], color=RED, lw=2, ls="--", label="accuracy the planner needs")
    axs[0, 0].legend(loc="upper right", fontsize=14)
    fig.suptitle(f"Error per dimension over {len(recs)} sim scenes ({len({r['set'] for r in recs})} sets, {len({r['style'] for r in recs})} board styles; +-0.5 deg / 1.5 mm calibration error, sensor noise, lighting)", fontsize=22)
    save(fig, out, "05_error_per_dimension", "One dot per scene and piece type: estimate minus truth. Green = median |error|, orange = 95th percentile, red dashed = accuracy the IK planner needs (king height 3 mm, crown radius 1 mm).")


def slide_board(recs, out):
    names = [f"{r['set'][:12]}\n{r['style'][:10]}\nb{r['border_gt']:g} t{r['thick_gt']:g}" for r in recs]
    fig, axs = plt.subplots(2, 2, figsize=SIZE)
    for ax, (k, title) in zip(axs.ravel(), (("square_err", "square size error (mm)"), ("thickness_err", "thickness error (mm)"), ("border_err", "border width error (mm)"), ("z_err", "surface height error (mm)"))):
        v = [r["board"].get(k) for r in recs]
        x = np.arange(len(recs))
        ok = [i for i, a in enumerate(v) if a is not None]
        ax.bar(ok, [v[i] for i in ok], color=BLUE)
        for i, a in enumerate(v):
            if a is None:
                ax.text(i, 0.2, "unknown", rotation=90, ha="center", va="bottom", color=RED, fontsize=13)
        ax.axhline(0, color="k", lw=1)
        ax.set_xticks(x)
        ax.set_xticklabels(names, fontsize=8)
        ax.set_title(title)
    fig.suptitle("Board metrology on the sim bench (estimated calibration, noisy corners)", fontsize=22)
    save(fig, out, "02_board", "Board square size, thickness, border width and surface height versus truth, per scene. Red 'unknown' = the border could not be found (frame the colour of the table); the planner then assumes 50 mm.")


def draw_fit(img, fit, cams_est, size, gt=None, cams_true=None):
    from board_geometry import Camera
    from scene_metrology import pieces as PC
    from scene_metrology.lathe import FastCam, draw_head, draw_piece
    out = {}
    for v, cam in cams_est.items():
        fc = FastCam(cam, size)
        sh = (fit.get("shifts") or {}).get(v, [0.0, 0.0])
        fc.cx += sh[0]
        fc.cy += sh[1]
        im = img[v].copy()
        for i, p in enumerate(fit["pieces"]):
            q = fit["params"][p["letter"]]
            zs, rs = PC.profile_zr(q["h"], q["r"])
            cv = np.zeros(size[::-1], np.uint8)
            c = np.array(p["c0"][:2]) + np.array(fit["offsets"][i])
            draw_piece(cv, fc, c[0], c[1], fit["z0"], zs, rs)
            if p["letter"] == "N":
                hd = fit["head"]
                draw_head(cv, fc, c[0], c[1], fit["z0"], fit["phi"][i], hd[0], hd[1], hd[2], min(hd[3], q["h"]))
            cs, _ = cv2.findContours((cv > 127).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(im, cs, -1, (255, 140, 0), 2)
        out[v] = im
    return out


def slide_fits(recs, cases_dir, out, maxn=3):
    import metrology_sim as MS
    n = 0
    for r in recs:
        if n >= maxn or "fit" not in r:
            continue
        f = Path(cases_dir) / r["case"]
        if not f.exists():
            continue
        c = MS.load_case(str(f))
        ims = draw_fit(c.images, r["fit"], c.cams_est, c.size)
        fig, axs = plt.subplots(1, 2, figsize=SIZE)
        for ax, v in zip(axs, ("overhead", "diag")):
            ax.imshow(ims[v])
            ax.set_axis_off()
            ax.set_title(f"{v}: fitted silhouettes (orange)")
        fig.suptitle(f"{r['set']} on a {r['style']} board: fitted piece silhouettes over the image", fontsize=22)
        fig.tight_layout()
        save(fig, out, f"04_fit_{r['set']}_{r['style']}", f"Silhouettes of the fitted per-type lathe profiles (plus knight head box), drawn at the fitted piece centres in the ESTIMATED cameras, over the {r['set']} / {r['style']} scene.")
        n += 1


def slide_uncertainty(recs, out):
    sg = MR.calibrate_sigma(recs) if len(recs) >= 4 else None
    if not sg:
        return
    E, S, Z = [], [], []
    for r in recs:
        for t, v in r["types"].items():
            if "sigma" not in v:
                continue
            for d in MR.DIMS:
                fl = sg["floors"][d].get(t, 1.0)
                E.append(v["err"][d])
                S.append(v["sigma"][d])
                Z.append(v["err"][d] / np.hypot(v["sigma"][d], fl))
    E, S, Z = np.array(E), np.array(S), np.array(Z)
    fig, axs = plt.subplots(1, 3, figsize=SIZE)
    axs[0].scatter(S, np.abs(E), s=40, color=BLUE, alpha=0.6)
    axs[0].axhline(np.median(np.abs(E)), color=GREEN)
    axs[0].set_xlabel("raw fit sigma (mm)")
    axs[0].set_ylabel("|error| (mm)")
    axs[0].set_title(f"raw Gauss-Newton sigma: inside 1 sigma {sg['raw']['c1']*100:.0f} %, 2 sigma {sg['raw']['c2']*100:.0f} %")
    fl = [(f"{d[:5]}/{t}", b) for d in MR.DIMS for t, b in sg["floors"][d].items()]
    axs[1].barh(range(len(fl)), [b for _, b in fl], color=ORANGE)
    axs[1].set_yticks(range(len(fl)))
    axs[1].set_yticklabels([n for n, _ in fl], fontsize=8)
    axs[1].set_title("floor b(dimension, type) added in quadrature (mm)")
    axs[2].hist(np.clip(Z, -5, 5), bins=40, color=BLUE, alpha=0.8)
    t_ = sg["test"]
    axs[2].set_title(f"z = error / sigma_total, held-out halves\n1 sigma {t_['c1']*100:.0f} % (68 % ideal), 2 sigma {t_['c2']*100:.0f} % (95 %), rms z {t_['z_rms']:.2f}")
    fig.suptitle("Does the reported uncertainty mean what it says?", fontsize=22)
    save(fig, out, "06_uncertainty", "Left: the raw fit sigma is about 0.5 mm everywhere while the real errors are larger and differ by type (occlusion, segmentation edges, calibration), so it is not usable alone. Middle: the floor b per dimension and type, the RMS error on a random half of the scenes. Right: z-scores on the OTHER half, averaged over 20 random splits; 68 % / 95 % would be perfect calibration.")


def slide_methods(recs, out):
    M = MR.methods(recs)
    fig, ax = plt.subplots(figsize=SIZE)
    w = 0.26
    for j, (k, lab, col) in enumerate((("A", "A single view, vertical axis", ORANGE), ("B", "B two views (height + cap radius)", PURPLE), ("M", "joint silhouette fit", BLUE))):
        med = [M[t][f"{k}_median"] for t in "KQRBNP"]
        p95 = [M[t][f"{k}_p95"] for t in "KQRBNP"]
        x = np.arange(6) + (j - 1) * w
        ax.bar(x, med, w, color=col, label=lab)
        ax.errorbar(x, med, yerr=[np.zeros(6), np.maximum(np.array(p95) - np.array(med), 0)], fmt="none", ecolor="k", capsize=5)
    ax.set_xticks(range(6))
    ax.set_xticklabels([TYPE_NAMES[t] for t in "KQRBNP"])
    ax.set_ylabel("|height error|, median (bar) and 95th percentile (whisker), mm")
    ax.set_title("Piece height: three estimators on the same scenes")
    ax.legend(fontsize=16)
    save(fig, out, "07_methods", "Height error of the three estimators. A reads the last piece pixel above the base along the vertical (biased high by the cap: r_cap tan(elevation)), B solves height and cap radius from the two camera elevations, the joint silhouette fit models the whole turned profile in both views.")


def slide_decisions(decs, out):
    if not decs:
        return
    fig, ax = plt.subplots(figsize=SIZE)
    rows, labels = [], []
    for d in decs:
        for k, c in d["cases"].items():
            rows.append(c)
            labels.append(f"{d['set'][:14]}  {k}")
    col = []
    for c in rows:
        col.append(RED if c["danger"] else (ORANGE if c["false_alarm"] else GREEN))
    y = np.arange(len(rows))
    tc = [c["truth_clear_mm"] if c["truth_clear_mm"] is not None else -2 for c in rows]
    ec = [c["est_plan_true_clear_mm"] if c["est_plan_true_clear_mm"] is not None else -2 for c in rows]
    ax.barh(y + 0.2, tc, 0.4, color=GREY, label="plan from the TRUE set: clearance")
    ax.barh(y - 0.2, ec, 0.4, color=col, label="plan from the ESTIMATED set, checked against the true set")
    ax.axvline(0.6, color="k", ls="--", lw=1.5)
    ax.text(0.65, len(rows) - 0.3, "MIN_CLEAR 0.6 mm", fontsize=13)
    ax.set_yticks(y)
    ax.set_yticklabels(labels, fontsize=10)
    ax.set_xlabel("minimum clearance along the descent (mm); -2 = no plan")
    ax.set_title(f"Grasp and castling decisions from the estimated profile: {sum(c['agree'] for c in rows)}/{len(rows)} agree with the true set; {sum(c['danger'] for c in rows)} dangerous, {sum(c['false_alarm'] for c in rows)} false alarms")
    ax.legend(fontsize=15, loc="lower right")
    save(fig, out, "08_decisions", "For each case the planner plans the grasp (castling: the rook next to the king after the king moved, FIDE 3.8.2) in a world built from the true set and in one built from the estimated profile (+2 sigma). The estimated plan's joint path is then checked against the TRUE geometry. Green = same decision and safe, red = the estimate said feasible but the true clearance is below MIN_CLEAR (danger), orange = false alarm.")


def slide_resolution(syn, out):
    if not syn:
        return
    syn = sorted(syn, key=lambda s: s["width"])
    fig, axs = plt.subplots(1, 2, figsize=SIZE)
    for t, col in zip("KQRBNP", (RED, PURPLE, BLUE, GREEN, ORANGE, GREY)):
        axs[0].plot([s["width"] for s in syn], [abs(s["types"][t]["h_err"]) for s in syn], "o-", color=col, label=TYPE_NAMES[t])
        axs[1].plot([s["width"] for s in syn], [s["types"][t]["r_rms"] for s in syn], "o-", color=col, label=TYPE_NAMES[t])
    for ax, ttl in zip(axs, ("|height error| (mm)", "radius profile rms error (mm)")):
        ax.set_xlabel("image width (px), 16:9")
        ax.set_title(ttl)
        ax.set_xscale("log")
        ax.set_xticks([s["width"] for s in syn])
        ax.set_xticklabels([str(s["width"]) for s in syn])
    axs[0].legend(fontsize=14)
    fig.suptitle("Closed-loop accuracy versus camera resolution (perfect colour classification, 10 % boundary-pixel flips, FIDE C.02 set)", fontsize=20)
    save(fig, out, "09_resolution", "Same scene rasterised at 640 to 3840 px wide with 10 % random boundary-pixel flips (segmentation edge noise). Geometry, not pixels, limits the fit above ~960 px: the remaining error is the shape model (13-27 radius nodes) and the part of the silhouette no camera sees.")


def slide_wrist(wr, base, out):
    if not wr:
        return
    fig, ax = plt.subplots(figsize=SIZE)
    for k, t in enumerate("KQR"):
        e0 = [abs(r["types"][t]["err"]["crown_radius"]) for r in base if t in r["types"]]
        e1 = [abs(r["types"][t]["err"]["crown_radius"]) for r in wr if t in r["types"]]
        ax.bar(k - 0.2, np.median(e0) if e0 else 0, 0.35, color=BLUE, label="overhead + diagonal" if k == 0 else None)
        ax.bar(k + 0.2, np.median(e1) if e1 else 0, 0.35, color=GREEN, label="+ wrist close-up" if k == 0 else None)
    ax.axhline(1.0, color=RED, ls="--")
    ax.set_xticks(range(3))
    ax.set_xticklabels(["king", "queen", "rook"])
    ax.set_ylabel("median |crown radius error| (mm)")
    ax.set_title("What the wrist close-up adds for the critical pieces")
    ax.legend(fontsize=16)
    save(fig, out, "10_wrist", "Crown radius error of the king, queen and rook with and without the wrist-camera side look (extra silhouette layers in the same fit). Red = 1 mm, the planner's need for the king crown.")


def main():
    a = sys.argv[1:]
    out = Path(a[0])

    def args(flag):
        if flag not in a:
            return []
        i = a.index(flag) + 1
        res = []
        while i < len(a) and not a[i].startswith("--"):
            res.append(a[i])
            i += 1
        return res

    recs = load_evals(args("--evals"))
    cases = (args("--cases") or [None])[0]
    decs = [json.load(open(f)) for f in args("--decisions")]
    syn = [json.load(open(f)) for f in args("--syn")]
    wr = load_evals(args("--wrist"))
    if recs:
        slide_board(recs, out)
        slide_errors(recs, out)
        slide_uncertainty(recs, out)
        slide_methods(recs, out)
        if cases:
            slide_fits(recs, cases, out)
    slide_decisions(decs, out)
    slide_resolution(syn, out)
    slide_wrist(wr, recs, out)


if __name__ == "__main__":
    main()
