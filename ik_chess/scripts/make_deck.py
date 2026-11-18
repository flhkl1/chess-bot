"""Build the feh deck results/ik_chess/feh/ (PNG slides + captions/<name>.txt) from results/ik_chess/eval/*.jsonl,
ik_chess/demos/*.json|mp4, results/ik_chess/opera/*.json and the motion json files. Re-run after new data lands:
  python ik_chess/scripts/make_deck.py        (from the repo root)
View: feh -F -D 8 --info 'cat results/ik_chess/feh/captions/$(basename %f .png).txt' results/ik_chess/feh/*.png  (see feh/show.sh)"""
import glob, json, os, sys
from pathlib import Path
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results" / "ik_chess" / "feh"
CAP = OUT / "captions"
EVAL = ROOT / "results" / "ik_chess" / "eval"
DEMOS = ROOT / "ik_chess" / "demos"
OPERA = ROOT / "results" / "ik_chess" / "opera"
OUT.mkdir(parents=True, exist_ok=True)
CAP.mkdir(exist_ok=True)
C = {"oracle": "#7f7f7f", "nowrist": "#d55e00", "wrist": "#0072b2", "wrist+adjust": "#009e73"}
plt.rcParams.update({"font.size": 13, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 100})


def save(fig, name, caption):
    fig.savefig(OUT / f"{name}.png", bbox_inches="tight", dpi=100)
    plt.close(fig)
    (CAP / f"{name}.txt").write_text(caption.strip() + "\n")
    print("slide", name)


def load():
    rows = []
    for f in sorted(glob.glob(str(EVAL / "*.jsonl"))):
        for ln in open(f):
            try:
                r = json.loads(ln)
            except Exception:
                continue
            r["file"] = Path(f).stem
            rows.append(r)
    return rows


def cond(r):
    if r["mode"] == "wrist" and r.get("adjust"):
        return "wrist+adjust"
    return r["mode"]


def frame(mp4, frac):
    cap = cv2.VideoCapture(str(mp4))
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.set(cv2.CAP_PROP_POS_FRAMES, max(0, int(n * frac)))
    ok, im = cap.read()
    return cv2.cvtColor(im, cv2.COLOR_BGR2RGB) if ok else None


def montage(files, title, name, caption, cols=3, fracs=(0.5,)):
    imgs = []
    for f in files:
        for fr in fracs:
            im = frame(f, fr)
            if im is not None:
                imgs.append((Path(f).stem, im))
    if not imgs:
        return
    rows = int(np.ceil(len(imgs) / cols))
    fig, ax = plt.subplots(rows, cols, figsize=(5.2 * cols, 3.1 * rows + 0.6), squeeze=False)
    for a in ax.ravel():
        a.axis("off")
    for a, (nm, im) in zip(ax.ravel(), imgs):
        a.imshow(im)
        a.set_title(nm, fontsize=12)
    fig.suptitle(title, fontsize=16)
    save(fig, name, caption)


def main():
    rows = load()
    ok = [r for r in rows if r["mode"] != "x"]
    # ---- 01 overview ---------------------------------------------------------------------------------
    fig = plt.figure(figsize=(14, 7.5))
    ax = fig.add_axes([0.03, 0.05, 0.94, 0.9]); ax.axis("off")
    byc = {}
    for r in ok:
        byc.setdefault(cond(r), []).append(r)
    lines = ["IK-only chess player in simulation (extended SO-101, 40 mm squares, 25 % random piece offsets + random yaw)", ""]
    for c, rs in byc.items():
        succ = np.mean([r["ok"] for r in rs]) * 100
        errs = [r["err_mm"] for r in rs if r["ok"] and np.isfinite(r["err_mm"])]
        lines.append(f"{c:14s}  n={len(rs):3d}  success {succ:4.0f} %   placement error {np.median(errs) if errs else float('nan'):4.1f} mm (median)   "
                     f"time/move {np.mean([r['sim_s'] for r in rs]):4.1f} s")
    lines += ["", "Move types: normal, capture, castling (both), en passant, promotion; clock pressed after every move; two arms play the Opera Game.",
              "Perception: OVERHEAD = square occupancy (sim shortcut, flagged), WRIST camera refines the exact piece centre while hovering."]
    ax.text(0, 1, "\n".join(lines), va="top", family="monospace", fontsize=12)
    save(fig, "01-01_overview", "Overview of the IK-only chess player in sim. Rows: perception mode (oracle = ground-truth upper bound, nowrist = square centre only, wrist = wrist-camera refinement, wrist+adjust = plus re-centre of off-centre pieces). Numbers are from results/ik_chess/eval/*.jsonl (random legal positions, rare move types oversampled).")
    # ---- 02 move types -----------------------------------------------------------------------------------
    montage([DEMOS / f"{n}.mp4" for n in ("normal", "capture", "castle_k", "castle_q", "ep", "promo") if (DEMOS / f"{n}.mp4").exists()],
            "Every move type, both arms' view from the 3/4 camera (overhead inset)", "02-01_move_types",
            "Key frames of the demo clips in ik_chess/demos/: normal, capture (victim to a reachable graveyard slot first), castling king- and queen-side, en passant (victim removed from its own square), promotion (pawn to graveyard, spare queen placed). The arm presses the clock after each move and returns home.")
    ops = sorted(glob.glob(str(DEMOS / "opera_game*.mp4")))
    if ops:
        montage(ops[:1], "Two arms play the Opera Game (Morphy vs Duke of Brunswick and Count Isouard, 1858)", "03-01_opera_game",
                "Frames of the two-robot Opera Game (ik_chess/demos/opera_game*.mp4): White arm on the far side, Black arm near, one shared clock between the tray blocks, all 33 plies from the PGN including captures, queenside castling and Rd8#.",
                cols=3, fracs=(0.1, 0.3, 0.5, 0.7, 0.85, 0.99))
    # ---- 04 motion ----------------------------------------------------------------------------------------
    try:
        b = json.load(open(ROOT / "results/ik_chess/baseline_motion.json"))["stock_e7e5_with_clock"]
        n = json.load(open(ROOT / "results/ik_chess/motion_new_e7e5_extended.json"))
        fig, ax = plt.subplots(1, 3, figsize=(13, 4))
        for a, (lab, kb, kn) in zip(ax, (("time per move (s)", b["time_s"], n["time_s"]), ("peak joint speed (rad/s)", b["peak_vel_cmd_rad_s"], n["peak_vel_cmd_rad_s"]),
                                         ("standing still (% of ticks)", b["still_frac"] * 100, n["still_frac"] * 100))):
            a.bar(["before", "after"], [kb, kn], color=["#7f7f7f", "#0072b2"])
            a.set_title(lab)
            for i, v in enumerate((kb, kn)):
                a.text(i, v, f"{v:.1f}", ha="center", va="bottom")
        save(fig, "04-01_motion_before_after", f"Motion before/after the trajectory rewrite, one move (e7e5 + clock + return home). Before: stock arm, constant-speed polyline with smoothstep, accel spikes {b['peak_acc_cmd_rad_s2']:.0f} rad/s^2 at waypoint joins. After: extended arm, time-parameterised (traj.py), peak accel {n['peak_acc_cmd_rad_s2']:.0f} rad/s^2, slow only near contact, free-space speed up to {n['peak_vel_cmd_rad_s']:.1f} rad/s.")
    except Exception as e:
        print("motion slide skipped", e)
    if not ok:
        return
    # ---- 05 success per move type -------------------------------------------------------------------------------
    kinds = ["normal", "capture", "castle", "en_passant", "promo_normal", "promo_capture"]
    conds = [c for c in ("oracle", "nowrist", "wrist", "wrist+adjust") if c in byc]
    fig, ax = plt.subplots(figsize=(13, 5))
    w = 0.8 / max(len(conds), 1)
    for i, c in enumerate(conds):
        vals, ns = [], []
        for k in kinds:
            rs = [r for r in byc[c] if r["kind"] == k]
            vals.append(np.mean([r["ok"] for r in rs]) * 100 if rs else np.nan)
            ns.append(len(rs))
        ax.bar(np.arange(len(kinds)) + i * w, vals, w, label=c, color=C[c])
        for j, (v, n) in enumerate(zip(vals, ns)):
            if n:
                ax.text(j + i * w, (0 if np.isnan(v) else v) + 1, f"n={n}", ha="center", fontsize=8, rotation=90)
    ax.set_xticks(np.arange(len(kinds)) + 0.4 - w / 2); ax.set_xticklabels(kinds)
    ax.set_ylabel("success (%)"); ax.set_ylim(0, 115); ax.legend(ncol=4)
    save(fig, "05-01_success_per_move_type", "Success per move type and perception mode (a move succeeds if the target square is occupied, no other piece moved more than 5 mm or tilted more than 10 deg, and the clock was pressed). n above each bar; small n means wide uncertainty. Rare move types are oversampled in the eval.")
    # ---- 06 placement error --------------------------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(11, 5))
    data = [[r["err_mm"] for r in byc[c] if r["ok"] and np.isfinite(r["err_mm"])] for c in conds]
    ax.boxplot(data, labels=conds, showfliers=True)
    ax.set_ylabel("placement error (mm)"); ax.axhline(0.18 * 40, color="k", ls=":", lw=1); ax.text(0.55, 7.4, "adjust threshold (18 % of a square)", fontsize=9)
    save(fig, "06-01_placement_error", "Placement error of the moved piece (distance from the square centre, mm) for successful moves; dotted line = the adjust threshold. Wrist refinement removes the 5-10 mm piece-offset error that the square-centre-only mode leaves.")
    # ---- 07 time / tilt ------------------------------------------------------------------------------------------
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.5))
    ax[0].boxplot([[r["sim_s"] for r in byc[c]] for c in conds], labels=conds); ax[0].set_ylabel("time per move (s)")
    ax[1].hist([[r["max_tilt"] for r in byc[c]] for c in conds], label=conds, color=[C[c] for c in conds], bins=[0, 4, 9, 14, 16])
    ax[1].set_xlabel("max approach tilt used in the move (deg)"); ax[1].legend()
    save(fig, "07-01_time_and_tilt", "Time per move (sim seconds, includes clock press and return home; captures and castling take two pick-and-places) and the maximum gripper tilt used per move: the planner is limited to 15 deg, as required by the all-squares-green reach criterion.")
    # ---- 08 perturbed camera -----------------------------------------------------------------------------------------
    pert = [(0, 0), (1, 1), (2, 2)]
    ys, ns = [], []
    for rot, tr in pert:
        rs = [r for r in ok if r["mode"] == "wrist" and not r.get("adjust") and r["rot"] == rot and r["trans"] == tr and r["cfg"]["piece_set"] == "kripner"]
        e = [r["err_mm"] for r in rs if r["ok"] and np.isfinite(r["err_mm"])]
        ys.append(np.median(e) if e else np.nan); ns.append(len(rs))
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.bar([f"{a} deg / {b} mm" for a, b in pert], ys, color="#0072b2")
    for i, n in enumerate(ns):
        ax.text(i, 0.1, f"n={n}", ha="center", color="w")
    ax.set_ylabel("median placement error (mm)"); ax.set_xlabel("hand-eye error of the wrist camera pose")
    save(fig, "08-01_perturbed_camera", "Robustness of the wrist refinement to a perturbed hand-eye calibration (camera pose error applied to what the refiner believes). Larger errors shift the estimate; REAL_ROBOT.md therefore keeps the hand-eye calibration step mandatory.")
    # ---- 09 failures by phase -------------------------------------------------------------------------------------
    fails = [r for r in ok if not r["ok"]]
    ph = {}
    for r in fails:
        k = (r.get("phase") or "knock") + ":" + (r.get("why") or "")[:28]
        ph[k] = ph.get(k, 0) + 1
    fig, ax = plt.subplots(figsize=(12, max(3, 0.4 * len(ph) + 1)))
    items = sorted(ph.items(), key=lambda kv: kv[1])
    ax.barh([k for k, _ in items], [v for _, v in items], color="#d55e00")
    ax.set_xlabel(f"failed trials ({len(fails)} of {len(ok)})")
    save(fig, "09-01_failures_by_phase", "Failures by phase and cause over all eval trials. Most failures are planning failures (no collision-free grasp of a tall piece next to the base or at the far rank), not knocks; knocks are counted separately and the target is near zero.")
    # ---- 10 adjust ----------------------------------------------------------------------------------------------------
    adj = [(a["before_mm"], a.get("after_mm")) for r in ok for a in r.get("adjusts", [])]
    fig, ax = plt.subplots(figsize=(9, 4.5))
    if adj:
        bef = [a for a, _ in adj]; aft = [b for _, b in adj if b is not None]
        ax.hist(bef, bins=12, alpha=0.6, label=f"before ({len(bef)} looks)", color="#d55e00")
        if aft:
            ax.hist(aft, bins=12, alpha=0.6, label=f"after re-centre ({len(aft)} adjusts)", color="#009e73")
        ax.legend()
    ax.set_xlabel("piece offset from the square centre (mm)")
    save(fig, "10-01_adjust", "Adjust behaviour: after placing, the wrist camera looks at the piece; when it is more than 18 % of a square off-centre the piece is grasped, lifted and set down on the square centre. Histogram: true offsets at each look (before) and after re-centring.")
    (OUT / "show.sh").write_text("#!/bin/sh\ncd \"$(dirname \"$0\")\" && feh -F -D 8 --info 'cat captions/$(basename %f .png).txt' *.png\n")
    os.chmod(OUT / "show.sh", 0o755)


if __name__ == "__main__":
    main()
