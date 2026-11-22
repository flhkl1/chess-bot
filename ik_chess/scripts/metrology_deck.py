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
    return MR.load(files)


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
        fig, axs = plt.subplots(1, 2, figsize=(23, 9.5))
        for ax, v in zip(axs, ("overhead", "diag")):
            ys, xs = np.nonzero(np.any(ims[v] != c.images[v], axis=2))
            x0, x1, y0, y1 = max(xs.min() - 40, 0), min(xs.max() + 40, c.size[0]), max(ys.min() - 40, 0), min(ys.max() + 40, c.size[1])
            ax.imshow(ims[v][y0:y1, x0:x1])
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
                Z.append(v["err"][d] / fl)
    E, S, Z = np.array(E), np.array(S), np.array(Z)
    fig, axs = plt.subplots(1, 3, figsize=SIZE)
    axs[0].scatter(S, np.abs(E), s=40, color=BLUE, alpha=0.6)
    axs[0].axhline(np.median(np.abs(E)), color=GREEN)
    axs[0].set_xlabel("raw fit sigma (mm)")
    axs[0].set_ylabel("|error| (mm)")
    axs[0].set_title("fit sigma used in the profile (before the floor)", fontsize=16)
    fl = [(f"{d[:5]}/{t}", b) for d in MR.DIMS for t, b in sg["floors"][d].items()]
    axs[1].barh(range(len(fl)), [b for _, b in fl], color=ORANGE)
    axs[1].set_yticks(range(len(fl)))
    axs[1].set_yticklabels([n for n, _ in fl], fontsize=8)
    axs[1].set_title("floor b(dimension, type): held-out RMS error (mm)", fontsize=16)
    axs[2].hist(np.clip(Z, -5, 5), bins=40, color=BLUE, alpha=0.8)
    t_ = sg["test"]
    axs[2].set_title(f"z = error / floor, held-out halves: 1 sigma {t_['c1']*100:.0f} % (68 % ideal)\n2 sigma {t_['c2']*100:.0f} % (95 %), 95th percentile of |z| = {sg['k95']:.2f}", fontsize=16)
    fig.suptitle("Does the reported uncertainty mean what it says?", fontsize=22)
    save(fig, out, "06_uncertainty", "Left: the Gauss-Newton sigma of the fit (as stored in the profile) is a constant ~0.5 mm or the 2 mm fallback while the real errors differ by type (occlusion, segmentation edges, calibration), so it is not usable alone. Middle: the floor b per dimension and type = the RMS error on a random half of the scenes. Right: z-scores on the OTHER half, averaged over 20 random splits; 68 % / 95 % would be perfect calibration.")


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
    ax.legend(fontsize=16, loc="upper left")
    save(fig, out, "07_methods", "Height error of the three estimators. A reads the last piece pixel above the base along the vertical (biased high by the cap: r_cap tan(elevation)), B solves height and cap radius from the two camera elevations, the joint silhouette fit models the whole turned profile in both views. Median: the joint fit wins for king, rook, pawn, loses for queen and knight (single-view axis top has the lower median there); 95th percentile (whiskers): the joint fit wins everywhere.")


def slide_decisions(decs, out):
    if not decs:
        return
    fig, ax = plt.subplots(figsize=SIZE)
    rows, labels = [], []
    for d in decs:
        for k, c in d["cases"].items():
            rows.append(c)
            labels.append(f"{d['set'][:14]}{d.get('_var', '')}  {k}")
    col = []
    for c in rows:
        col.append(RED if c["danger"] else (ORANGE if c["false_alarm"] else GREEN))
    y = np.arange(len(rows))
    tc = [min(c["truth_clear_mm"], 15.0) if c["truth_clear_mm"] is not None else -2 for c in rows]
    ec = [min(c["est_plan_true_clear_mm"], 15.0) if c["est_plan_true_clear_mm"] is not None else -2 for c in rows]
    ax.barh(y + 0.2, tc, 0.4, color=GREY, label="plan from the TRUE set: clearance")
    ax.barh(y - 0.2, ec, 0.4, color=col, label="plan from the ESTIMATED set, checked against the true set")
    ax.axvline(0.6, color="k", ls="--", lw=1.5)
    ax.text(0.8, len(rows) - 0.3, "MIN_CLEAR 0.6 mm", fontsize=13)
    ax.set_yticks(y)
    ax.set_yticklabels(labels, fontsize=10)
    ax.set_xlabel("minimum clearance along the descent (mm), clipped at 15 (nothing within reach); -2 = no plan")
    ax.set_title(f"Grasp and castling decisions from the estimated profile: {sum(c['agree'] for c in rows)}/{len(rows)} agree with the true set; {sum(c['danger'] for c in rows)} dangerous, {sum(c['false_alarm'] for c in rows)} false alarms")
    ax.legend(fontsize=15, loc="lower right")
    save(fig, out, "08_decisions", "For each case the planner plans the grasp (castling: the rook next to the king after the king moved, FIDE 3.8.2) in a world built from the true set and in one built from the estimated profile (+2 sigma). The estimated plan's joint path is then checked against the TRUE geometry. Green = same decision and safe, red = the estimate said feasible but the true clearance is below MIN_CLEAR (danger), orange = false alarm. Rows marked k0 use the un-inflated point estimate (an under-sized model): the two red bars are there, on the queen grasp.")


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
        ax.minorticks_off()
        ax.set_xticks([s["width"] for s in syn])
        ax.set_xticklabels([str(s["width"]) for s in syn])
    axs[0].legend(fontsize=14)
    fig.suptitle("Closed-loop accuracy versus camera resolution (perfect colour classification, 10 % boundary-pixel flips, FIDE C.02 set)", fontsize=20)
    save(fig, out, "09_resolution", "Same scene rasterised at 640 to 3840 px wide with 10 % random boundary-pixel flips (segmentation edge noise). Geometry, not pixels, limits the fit above ~960 px: the remaining error is the shape model (13-27 radius nodes) and the part of the silhouette no camera sees.")


def slide_wrist(wr, base, out):
    """wr / base: eval records of the SAME scenes with and without the wrist close-up (K, Q, R)."""
    if not wr or not base:
        return
    fig, axs = plt.subplots(1, 2, figsize=SIZE)
    for ax, (d, ttl) in zip(axs, (("crown_radius", "crown radius"), ("height", "height"))):
        for k, t in enumerate("KQR"):
            e0 = [abs(r["types"][t]["err"][d]) for r in base if t in r["types"]]
            e1 = [abs(r["types"][t]["err"][d]) for r in wr if t in r["types"]]
            ax.bar(k - 0.2, np.mean(e0), 0.35, color=BLUE, label="overhead + diagonal" if k == 0 else None)
            ax.bar(k + 0.2, np.mean(e1), 0.35, color=GREEN, label="+ wrist close-up" if k == 0 else None)
            ax.scatter(np.full(len(e0), k - 0.2), e0, color="k", s=25, zorder=3)
            ax.scatter(np.full(len(e1), k + 0.2), e1, color="k", s=25, zorder=3)
        ax.set_xticks(range(3))
        ax.set_xticklabels(["king", "queen", "rook"])
        ax.set_title(f"|{ttl} error| (mm), mean of {len(wr)} scenes, dots = scenes")
    axs[0].axhline(1.0, color=RED, ls="--")
    axs[1].axhline(3.0, color=RED, ls="--")
    axs[0].legend(fontsize=15)
    fig.suptitle("Wrist close-up (extra silhouette layers in the fit): first batch of views, same scenes with and without", fontsize=20)
    save(fig, out, "10_wrist", "Same three scenes measured without and with the wrist-camera look at the king, queen and rook (640x360 wrist image at ~110-300 mm). Crown radius improves a little for the king and queen, nothing improves for the height, the rook gets worse. These first views came from a coarse pose search that allowed rolled cameras with the gripper jaws in view (see the example in the PR); the planner now requires <12 deg roll and a ray-cast line of sight to the target at three heights, re-rendering is queued. Treat this slide as a negative first result, not as the limit of the method.")


def slide_overview(recs, out, summ):
    fig = plt.figure(figsize=SIZE)
    ax = fig.add_axes([0.02, 0.62, 0.96, 0.34])
    ax.set_axis_off()
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 30)
    boxes = [(1, "overhead + diagonal\nimages, calibration,\nstart FEN"), (21, "board: corners (#35),\nthickness from the wall,\nborder from plane-\nconsistent edges"),
             (41, "pieces: colour\nsegmentation, joint\nsilhouette fit per type\n(+ wrist look)"), (61, "uncertainty:\nfit sigma + bench floor\nper dimension and type"),
             (81, "scene_profile.json\n-> planner (collision,\ngrasp heights, margins)\n+ placement advice")]
    for x, t in boxes:
        ax.add_patch(plt.Rectangle((x, 7), 17, 14, fc="#eff6ff", ec=BLUE, lw=2))
        ax.text(x + 8.5, 14, t, ha="center", va="center", fontsize=16)
    for x in (18, 38, 58, 78):
        ax.annotate("", xy=(x + 3, 15), xytext=(x, 15), arrowprops=dict(arrowstyle="->", lw=2.5, color=GREY))
    ax.text(50, 27, "On-scene metrology: the robot measures the board and the pieces before it plays", ha="center", fontsize=24, weight="bold")
    ax2 = fig.add_axes([0.04, 0.06, 0.92, 0.52])
    ax2.set_axis_off()
    D = summ["dims"]
    rows = [["quantity", "median |err|", "95th pct", "planner needs"],
            ["king height", f"{D['height/K']['median']:.1f} mm", f"{D['height/K']['p95']:.1f} mm", "3 mm"],
            ["king crown radius", f"{D['crown_radius/K']['median']:.1f} mm", f"{D['crown_radius/K']['p95']:.1f} mm", "1 mm"],
            ["queen crown radius", f"{D['crown_radius/Q']['median']:.1f} mm", f"{D['crown_radius/Q']['p95']:.1f} mm", "1 mm"],
            ["rook max radius", f"{D['max_radius/R']['median']:.1f} mm", f"{D['max_radius/R']['p95']:.1f} mm", "1 mm"],
            ["pawn height", f"{D['height/P']['median']:.1f} mm", f"{D['height/P']['p95']:.1f} mm", "-"],
            ["board square / thickness / border", f"{summ['board']['square_err']['median']:.2f} / {summ['board']['thickness_err']['median']:.2f} / {summ['board']['border_err']['median']:.1f} mm",
             f"{summ['board']['square_err']['p95']:.2f} / {summ['board']['thickness_err']['p95']:.1f} / {summ['board']['border_err']['p95']:.1f} mm", "-"]]
    tb = ax2.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="center")
    tb.auto_set_font_size(False)
    tb.set_fontsize(18)
    tb.scale(1, 3.3)
    fig.text(0.5, 0.01, f"{summ['n_cases']} sim scenes, estimated calibration (+-0.5 deg / 1.5 mm), sensor noise, lighting; raw errors (no bias correction); knight scored as its envelope", ha="center", fontsize=14)
    save(fig, out, "01_overview", "Overview. Pipeline (top) and the headline errors over the sim bench (bottom). The king height 95th percentile misses the planner's 3 mm because a king's thin cross is ~3 px wide at 1 px/mm: the wrist close-up is for that. Detail slides: board, segmentation, fits, error per dimension, uncertainty calibration, methods, calibration error, resolution, wrist, placement.")


def slide_segmentation(case_file, out):
    import metrology_sim as MS
    from board_geometry import fit_board
    from scene_metrology import estimate as E
    from scene_metrology.lathe import FastCam
    from scene_metrology.segment import segment
    c = MS.load_case(case_file)
    bm = fit_board([(c.cams_est[v], c.corners_px[v]) for v in c.images], z_prior_mm=c.gt["top_z_mm"])
    pcs = E.start_pieces(bm)
    fig, axs = plt.subplots(1, 2, figsize=SIZE)
    for ax, v in zip(axs, ("overhead", "diag")):
        sg = segment(c.images[v], FastCam(c.cams_est[v], c.size), bm, [dict(name=p.name, letter=p.letter, white=p.white, square=p.square) for p in pcs])
        im = c.images[v].copy()
        for col, rgb in (("w", (0, 220, 0)), ("b", (230, 30, 30))):
            m = sg["masks"][col]
            im[m] = (0.45 * im[m] + 0.55 * np.array(rgb)).astype(np.uint8)
        ax.imshow(im)
        ax.set_axis_off()
        ax.set_title(f"{v}: white pieces green, black red (separability w {sg['sep']['w']:.2f}, b {sg['sep']['b']:.2f})")
    fig.suptitle("Self-supervised colour segmentation: trained per scene on pixels whose class is known from the start FEN and the board geometry", fontsize=20)
    fig.tight_layout()
    save(fig, out, "03_segmentation", "Piece masks from a per-scene nearest-neighbour colour classifier in Lab. Positives: pixels on the known vertical axis of every piece (3-18 mm above the base). Negatives: empty squares (ranks 3-6), frame and table beside them, and every pixel outside the piece region (arm, trays, clock, background). A colour class with leave-one-out accuracy < 0.9 is dropped and reported.")


def slide_placement(profiles, out):
    rows = []
    for f in profiles:
        p = json.load(open(f))
        a = p["placement_advice"]
        b = p["board"]
        rows.append([Path(f).name[:34], f"{b['square']*1e3:.1f}", "unknown" if b["border"] is None else f"{b['border']*1e3:.0f}", f"{p['pieces']['K']['height']*1e3:.0f}",
                     "-" if a.get("gap_mm") is None else f"{a['gap_mm']:.0f}", "-" if not a.get("window_mm") else f"{a['window_mm'][0]:.0f}-{a['window_mm'][1]:.0f}", a["note"].replace(" (within the measurement tolerance of its edge)", " (at its edge)").replace("move the board ", "move ")])
    rows = [r for r in rows if not r[0].startswith("nw_")]
    fig, ax = plt.subplots(figsize=SIZE)
    ax.set_axis_off()
    tb = ax.table(cellText=rows, colLabels=["scene", "square mm", "border mm", "king mm (measured)", "gap mm", "reach window mm", "advice"], loc="upper center", cellLoc="left", colWidths=[0.27, 0.07, 0.07, 0.1, 0.07, 0.1, 0.3])
    tb.auto_set_font_size(False)
    tb.set_fontsize(13)
    tb.scale(1, 2.0)
    ax.set_title("Placement advice from the measured square, border and king height (sim boards stand at the recommended gap, so the advice is 'inside' up to calibration error)", fontsize=16)
    save(fig, out, "11_placement", "For every scene: the measured board and king, the gap from the pan axis to the near playing edge, the arm agent's reach window for that square size, border and king height (a taller king needs more room), and the advice. The measured gap carries the 3-6 mm calibration error of the board frame, so advice is given only beyond a 5 mm tolerance.")


def slide_calibration(cal_files, out):
    import collections
    levels = collections.defaultdict(list)
    for lab, f in cal_files:
        for r in json.load(open(f)):
            if "types" in r:
                levels[lab].append(r)
    if len(levels) < 2:
        return
    labs = sorted(levels, key=lambda k: float(k.split(",")[0]))
    fig, axs = plt.subplots(1, 3, figsize=SIZE)
    for ax, (t, d, ttl) in zip(axs, (("K", "height", "king height"), ("K", "crown_radius", "king crown radius"), ("R", "max_radius", "rook max radius"))):
        med = [np.median([abs(r["types"][t]["err"][d]) for r in levels[l]]) for l in labs]
        ax.plot(range(len(labs)), med, "o-", color=BLUE, lw=3, ms=12)
        ax.set_xticks(range(len(labs)))
        ax.set_xticklabels([f"{l.split(',')[0]} deg\n{l.split(',')[1]} mm" for l in labs])
        ax.set_title(ttl + ": median |err| (mm)")
    fig.suptitle("Sensitivity to the calibration error of the two cameras (rotation, translation; same images, different calibration draw)", fontsize=20)
    save(fig, out, "09b_calibration_error", "The same rendered scenes measured with different calibration errors in the two cameras: none, +-0.25 deg / 0.75 mm, +-0.5 deg / 1.5 mm (the bench default) and +-1 deg / 3 mm. Per-view pixel shifts are self-calibrated from the pieces and the corner offsets. Only 2 scenes: no trend is visible up to the largest error, nothing more can be claimed.")


def slide_scenery(delta, out):
    d = json.load(open(delta))
    keys = [f"{dim}/{t}" for dim in ("height", "max_radius", "crown_radius") for t in "KQRP" if f"{dim}/{t}" in d["dims"]]
    fig, axs = plt.subplots(1, 2, figsize=SIZE)
    x = np.arange(len(keys))
    for ax, (what, ttl) in zip(axs, (("median", "median |error| (mm)"), ("p95", "95th percentile |error| (mm)"))):
        ax.bar(x - 0.2, [d["dims"][k][f"old_{what}"] for k in keys], 0.38, color=BLUE, label="old look (grey floor, flat squares)")
        ax.bar(x + 0.2, [d["dims"][k][f"new_{what}"] for k in keys], 0.38, color=ORANGE, label="PR #102 scenery (oak, veneer, gloss, soft shadows)")
        ax.set_xticks(x)
        ax.set_xticklabels(keys, rotation=70, fontsize=12)
        ax.set_title(ttl)
    axs[0].legend(fontsize=14)
    B = d["board"]
    fig.suptitle(f"Size metrology, same {d['n_scenes']} scenes and seeds, old look vs new scenery: thickness measurable on 11 of 14 (was 14), surface height median {B['z_err']['old']['median']:.2f} -> {B['z_err']['new']['median']:.1f} mm", fontsize=18)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    save(fig, out, "12_scenery", "The same 14 scenes (same sets, seeds, calibration draws) rendered with the old look and with the new scenery, measured by the same pipeline. Max radius improves (the glossy pieces have a cleaner contrast against the veneer); king and queen crown radius and pawn / rook height get slightly worse in the median; the king height tail improves (14.6 -> 8.3 mm at the 95th percentile). The board thickness cannot be measured when the wall has the colour of the oak table, so the surface height falls back on the corner fit (median 2.7 mm, mostly the calibration frame error).")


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
    decs = []
    for f in args("--decisions"):
        dj = json.load(open(f))
        dj["_var"] = " k0" if f.endswith("_k0.json") else (" kf" if f.endswith("_kf.json") else "")
        decs.append(dj)
    syn = [json.load(open(f)) for f in args("--syn")]
    wr = load_evals(args("--wrist"))
    if recs:
        summ = json.load(open(args("--summary")[0])) if args("--summary") else None
        if summ:
            slide_overview(recs, out, summ)
        if args("--segcase"):
            slide_segmentation(args("--segcase")[0], out)
        if args("--profiles"):
            slide_placement(args("--profiles"), out)
        cal = args("--cal")
        if cal:
            slide_calibration([(Path(f).stem.split("_")[-1], f) for f in cal], out)
        slide_board(recs, out)
        slide_errors(recs, out)
        slide_uncertainty(recs, out)
        slide_methods(recs, out)
        if cases:
            slide_fits(recs, cases, out)
    if args("--delta"):
        slide_scenery(args("--delta")[0], out)
    slide_decisions(decs, out)
    slide_resolution(syn, out)
    slide_wrist(wr, load_evals(args("--wrist-base")), out)


if __name__ == "__main__":
    main()
