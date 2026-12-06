#!/usr/bin/env python3
"""Figures for the arm-choice deck from reach.json / tradeoffs.json / measurements.json (run reach.py and tradeoffs.py first).
  python plots.py --res results/arm_choice
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Rectangle

import kin
import reach

COL = {"stock": "#4c72b0", "extended": "#dd8452", "so6dof": "#55a868", "extended6dof": "#c44e52"}
LAB = {"stock": "Stock", "extended": "Extended (+50/+50)", "so6dof": "6-DoF elbow roll", "extended6dof": "Extended + 6-DoF (hypothetical)"}


def maxs(R, arm, pref, tau, fam="free"):
    rows = R[arm]["free"] if fam == "free" else R[arm]["families"][fam]
    ok = [r["s"] for r in rows if r.get(f"{pref}{tau}")]
    return max(ok) if ok else 0


def min_tilt(R, arm, s, pref="W", fam="free"):
    rows = R[arm]["free"] if fam == "free" else R[arm]["families"][fam]
    row = next(r for r in rows if r["s"] == s)
    for t in reach.TAUS:
        if row.get(f"{pref}{t}"):
            return t
    return np.nan


def fig_overview(R, out):
    fig = plt.figure(figsize=(15, 7.5))
    ax = fig.add_axes([0.04, 0.08, 0.40, 0.8]); ax.axis("off")
    txt = ("Which arm? The EXTENDED SO-101.\n\n"
           "Measured from the STLs (mm):\n"
           "  stock         shoulder-elbow 116, elbow-wrist 135\n"
           "  extended    165 (+49), 185 (+50)\n"
           "  6-DoF        116, 134  (same as stock; the roll\n"
           "                servo sits inside the forearm)\n\n"
           "The 6-DoF arm does NOT reach further.\n\n"
           "Largest board that works on all 64 squares\n"
           "(grasp + carry over a king + tray + clock):\n")
    for tau in (2, 15, 40, 60):
        txt += f"  tool tilt <= {tau:2d} deg:  stock {maxs(R,'stock','W',tau):.0f} mm,  extended {maxs(R,'extended','W',tau):.0f} mm\n"
    txt += "\nTarget 45-57 mm: extended does 45 mm at <= 40 deg\ntilt, 51 mm only at <= 60 deg, 57 mm not at all."
    ax.text(0, 1, txt, va="top", family="monospace", fontsize=11)
    ax = fig.add_axes([0.52, 0.12, 0.45, 0.76])
    taus = [2, 15, 30, 40, 50, 60]
    w = 0.38
    for k, arm in enumerate(("stock", "extended")):
        v = [maxs(R, arm, "W", t) for t in taus]
        b = ax.bar(np.arange(len(taus)) + (k - 0.5) * w, v, w, color=COL[arm], label=LAB[arm])
        for rect, val in zip(b, v):
            ax.text(rect.get_x() + w / 2, max(val, 25) + 0.6, f"{val:.0f}" if val else "none", ha="center", fontsize=9)
    for yv, nm in ((30.9, "Kripner 30.9"), (45, "medium 45"), (51, "USCF min 51"), (57, "USCF/FIDE std 57")):
        ax.axhline(yv, color="0.5", ls=":", lw=1); ax.text(len(taus) - 0.45, yv + 0.3, nm, fontsize=8, ha="right", color="0.3")
    ax.set_xticks(range(len(taus))); ax.set_xticklabels([f"<= {t} deg" for t in taus])
    ax.set_xlabel("allowed tilt of the gripper from straight down"); ax.set_ylabel("largest square size that works, mm")
    ax.set_ylim(25, 65); ax.legend(loc="upper left"); ax.set_title("Largest fully workable square size (best base placement)")
    fig.savefig(out, dpi=110); plt.close(fig)


def fig_boards(out):
    rows = [
        ["Source", "Square", "King height", "Board", "Note"],
        ["FIDE (Handbook annex 6.14.2, 2019/2021)", "50-60 mm", "95 mm (+-10%)", "~50-55 cm", "base 40-50% of height; square >= 2x pawn base"],
        ["FIDE (older E.I.01A text, Lombardia copy)", "50-65 mm", "85-105 mm", "", "same base rule"],
        ["USCF", "2-2.5 in (51-64 mm)", "3.375-4.5 in; std 3.75 in (95 mm)", "20-22 in", "std tournament set: 2.25 in = 57 mm squares"],
        ["House of Staunton regulation set", "2.25 in (57 mm)", "3.75 in (95 mm)", "16-21 in", "retailer"],
        ["Typical club / medium set", "~45-51 mm (1.75-2 in)", "~75-90 mm", "~38-45 cm", "our estimate; uscfsales: casual play 2-2.5 in"],
        ["Kripner's sim board (our checkpoint)", "30.9 mm", "63 mm", "29 cm", "toy scale"],
        ["Our Amazon set B07LF51GRC (issue #5)", "not retrievable", "not retrievable", "", "listing blocked (503/403): measure it"],
        ["TARGET RANGE", "45 ... 57 mm", "75 ... 95 mm", "", "king ~ 1.67 x square (USCF 3.75/2.25)"],
    ]
    fig, ax = plt.subplots(figsize=(15, 6)); ax.axis("off")
    import textwrap
    wr = [34, 20, 26, 10, 38]
    rows = [[textwrap.fill(c, wr[j]) for j, c in enumerate(r)] for r in rows]
    t = ax.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="left", colWidths=[0.27, 0.16, 0.19, 0.08, 0.3])
    t.auto_set_font_size(False); t.set_fontsize(10); t.scale(1, 2.8)
    for j in range(5):
        t[(len(rows) - 1, j)].set_facecolor("#ffe9b0")
    ax.set_title("Chess board and piece sizes", fontsize=13)
    fig.savefig(out, dpi=110, bbox_inches="tight"); plt.close(fig)


def fig_rz(out):
    fig, axs = plt.subplots(1, 3, figsize=(16, 6), sharey=True)
    for ax, tau in zip(axs, (2, 15, 45)):
        for arm in ("stock", "extended"):
            M = kin.reach_map(kin.load(arm), tau)
            ax.contour(np.arange(M.shape[1]) + kin.R0_MM, np.arange(M.shape[0]) + kin.Z0_MM, M.astype(float), [0.5], colors=[COL[arm]], linewidths=2)
            ax.plot([], [], color=COL[arm], label=LAB[arm])
        for s, ls in ((45, "--"), (51, "-."), (57, ":")):
            h = reach.heights(s)
            ax.axhline(h["g_pawn"], color="0.6", ls=ls, lw=0.8); ax.axhline(h["g_king"], color="0.6", ls=ls, lw=0.8)
            far = np.hypot(7.5 * s + reach.D_MIN, 3.5 * s)
            ax.axvline(far, color="k", ls=ls, lw=1); ax.text(far + 3, 330 - s, f"far corner, {s} mm sq", fontsize=8, rotation=90, va="top")
        ax.set_title(f"approach axis within {tau} deg of vertical", fontsize=11); ax.set_xlabel("r from the pan axis, mm"); ax.set_xlim(0, 560); ax.set_ylim(-10, 330)
        ax.grid(True, lw=0.3)
    axs[0].set_ylabel("TCP height above the table, mm"); axs[0].legend(loc="upper left")
    fig.suptitle("Where the gripper tip can go (inside the curve). Black lines: distance to the far board corner with the base behind the board at 60 mm. Grey: pawn/king grasp heights.")
    fig.savefig(out, dpi=100); plt.close(fig)


def square_min_tilt(arm, s, pos):
    Mp = reach.maps(arm); h = reach.heights(s); sq = reach.squares(s)
    r, az = reach.polar(np.array([pos], float), sq)
    out = np.full(64, np.nan)
    for tau in reversed(reach.TAUS):
        good = reach.ok(Mp[tau], r[0], h["g_pawn"]) & reach.ok(Mp[tau], r[0], h["g_king"]) & (np.abs(az[0]) <= reach.PAN_LIM)
        out[good] = tau
    return out.reshape(8, 8)


def fig_heat(R, out):
    cmap = ListedColormap(["#2ca02c", "#98df8a", "#ffdd57", "#ff9f40", "#d62728", "#7f7f7f"])
    bounds = [0, 5, 17, 35, 47, 75, 100]
    norm = BoundaryNorm(bounds, cmap.N)
    sizes = (45, 51, 57)
    fig, axs = plt.subplots(2, 3, figsize=(15, 10))
    for i, arm in enumerate(("stock", "extended")):
        for j, s in enumerate(sizes):
            ax = axs[i, j]
            # base behind the board, axis 60 mm from the near edge (the closest allowed)
            pos = (0.0, -(4 * s + reach.D_MIN))
            m = square_min_tilt(arm, s, pos)
            img = np.where(np.isnan(m), 90, m)
            for f in range(8):
                for r_ in range(8):
                    ax.add_patch(Rectangle(((f - 4) * s, (r_ - 4) * s), s, s, color=cmap(norm(img[r_, f])), ec="k", lw=0.5))
                    ax.text((f - 3.5) * s, (r_ - 3.5) * s, "-" if np.isnan(m[r_, f]) else f"{int(m[r_, f])}", ha="center", va="center", fontsize=7)
            ax.plot(*pos, "k^", ms=12); ax.text(pos[0] + 12, pos[1] - 8, "pan axis", fontsize=8)
            for rad in (kin_reach(arm, 2, s), ):
                pass
            ax.set_xlim(-300, 300); ax.set_ylim(-330, 300); ax.set_aspect("equal")
            ok_n = int((~np.isnan(m)).sum())
            ax.set_title(f"{LAB[arm].split(' (')[0]}, {s} mm squares: {ok_n}/64 graspable", fontsize=10)
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap), ax=axs, ticks=[2.5, 11, 26, 41, 61, 87], shrink=0.6)
    cb.ax.set_yticklabels(["<=2 (vertical)", "<=15", "<=30", "<=45", "<=70", "unreachable"])
    fig.suptitle("Top-down reach heat maps: base centred behind the board (pan axis 60 mm from the near edge). Number = smallest gripper tilt (deg from vertical) that grasps\nboth a pawn (mid-height) and a king (65% height) on that square; '-' = unreachable", fontsize=11)
    fig.savefig(out, dpi=100); plt.close(fig)


def kin_reach(*a):
    return None


def fig_min_tilt(R, out):
    fig, ax = plt.subplots(figsize=(11, 6.5))
    S = [r["s"] for r in R["stock"]["free"]]
    for arm in ("stock", "extended"):
        y = [min_tilt(R, arm, s) for s in S]
        ax.plot(S, y, "-o", ms=3, color=COL[arm], label=LAB[arm])
    for xv, nm in ((30.9, "Kripner"), (45, "medium"), (51, "USCF min"), (57, "standard")):
        ax.axvline(xv, color="0.5", ls=":"); ax.text(xv + 0.3, 66, nm, fontsize=8, rotation=90, va="top")
    ax.set_xlabel("square size, mm"); ax.set_ylabel("smallest gripper tilt from vertical that makes the whole board workable, deg")
    ax.set_ylim(0, 72); ax.set_xlim(30, 62); ax.legend(); ax.grid(True, lw=0.3)
    ax.set_title("Required approach tilt vs square size (best base placement; blank = not workable at 70 deg)")
    fig.savefig(out, dpi=110); plt.close(fig)


def fig_placement(R, out):
    pos, g = reach.grid(10.0)
    cases = [("stock", 31, 40), ("extended", 45, 40), ("extended", 51, 60), ("extended", 57, 70)]
    fig, axs = plt.subplots(1, 4, figsize=(19, 5.6))
    ext = [g[0] - 5, g[-1] + 5, g[0] - 5, g[-1] + 5]
    for ax, (arm, s, tau) in zip(axs, cases):
        e = reach.evaluate(arm, s, pos)
        n = np.where(e["free"], e[f"nG{tau}"], np.nan).reshape(len(g), len(g)) / 64
        im = ax.imshow(n, extent=ext, origin="lower", cmap="viridis", vmin=0, vmax=1)
        w = (e[f"W{tau}"] & e["free"]).reshape(len(g), len(g))
        if w.any():
            ax.contour(g, g, w.astype(float), [0.5], colors="r", linewidths=2)
        ax.add_patch(Rectangle((-4 * s, -4 * s), 8 * s, 8 * s, fill=False, ec="w", lw=2))
        ax.set_title(f"{LAB[arm].split(' (')[0]}, {s} mm squares, tilt <= {tau} deg\n{'red = fully workable placements' if w.any() else 'no fully workable placement'}", fontsize=10)
        ax.set_xlim(-520, 520); ax.set_ylim(-520, 520); ax.set_aspect("equal")
    fig.colorbar(im, ax=axs, shrink=0.7, label="fraction of the 64 squares graspable (pawn and king height)")
    fig.suptitle("Where the pan axis can go (arm faces the board centre, mm). White square = 8x8 playing area. Best spots: mid-side of the board, 55-90 mm off its edge.")
    fig.savefig(out, dpi=100); plt.close(fig)


def fig_accuracy(T, out):
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.5))
    for arm in ("stock", "extended"):
        a = T["accuracy"][arm]
        r = [e["r"] for e in a]
        axs[0].plot(r, [e["worst_backlash_mm"] for e in a], "-", color=COL[arm], label=f"{LAB[arm]} worst case")
        axs[0].plot(r, [e["rms_backlash_mm"] for e in a], "--", color=COL[arm], label=f"{LAB[arm]} RMS")
        axs[1].plot(r, [e["worst_enc_mm"] for e in a], "-", color=COL[arm], label=LAB[arm])
    axs[0].set_title("Backlash +-0.5 deg and encoder +-0.044 deg per joint (5 joints)"); axs[1].set_title("Encoder quantisation only (4096 counts/rev)")
    for ax in axs:
        ax.set_xlabel("reach r of the target on the table (z = 60 mm), mm"); ax.set_ylabel("TCP error, mm"); ax.grid(True, lw=0.3); ax.legend(fontsize=8)
    fig.suptitle("End-effector position error from joint errors. At equal r the extended arm is ~10% worse; its far squares are further out.")
    fig.savefig(out, dpi=110); plt.close(fig)


def fig_torque(T, out):
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.5))
    for ax, j in zip(axs, ("shoulder_lift", "elbow_flex")):
        for arm in ("stock", "extended"):
            a = [e for e in T["torque"][arm] if e["payload_kg"] > 0]
            ax.plot([e["r"] for e in a], [e[j] for e in a], "-", color=COL[arm], label=f"{LAB[arm]} + 60 g king")
        ax.axhline(reach_stall("7.4V"), color="r", ls="--"); ax.text(110, reach_stall("7.4V") + 0.03, "stall 7.4 V (19.5 kg.cm)", color="r", fontsize=8)
        ax.axhline(reach_stall("12V"), color="purple", ls="--"); ax.text(110, reach_stall("12V") + 0.03, "stall 12 V (30 kg.cm)", color="purple", fontsize=8)
        ax.axhline(0.5 * reach_stall("7.4V"), color="r", ls=":"); ax.text(110, 0.5 * reach_stall("7.4V") + 0.03, "50% of 7.4 V stall", color="r", fontsize=8)
        ax.set_title(f"{j}: static holding torque"); ax.set_xlabel("reach r (z = 60 mm), mm"); ax.set_ylabel("N.m"); ax.set_ylim(0, 3.2); ax.grid(True, lw=0.3); ax.legend(fontsize=8)
    fig.suptitle("Gravity torque (link masses of the models, extension estimated +17 g per link) with a 60 g weighted king; follower gear ratio is 1/345 on every joint")
    fig.savefig(out, dpi=110); plt.close(fig)


def fig_tradeoffs(R, T, out):
    def acc(arm, r, key="worst_backlash_mm"):
        e = [x for x in T["accuracy"][arm] if x["r"] == r]
        return f"{e[0][key]:.1f}" if e else "out of reach"
    def tq(arm, r, j="shoulder_lift"):
        e = [x for x in T["torque"][arm] if x["r"] == r and x["payload_kg"] > 0]
        if not e:
            return "out of reach"
        v = e[0][j]
        return f"{v:.2f} N.m ({100 * v / reach_stall('7.4V'):.0f}% / {100 * v / reach_stall('12V'):.0f}%)"
    rows = [
        ["", "Stock SO-101", "Extended (+50/+50)", "6-DoF elbow roll"],
        ["shoulder-elbow / elbow-wrist (measured)", "116 / 135 mm", "165 / 185 mm", "116 / 134 mm"],
        ["largest workable square, tilt <= 40 deg", f"{maxs(R,'stock','W',40):.0f} mm", f"{maxs(R,'extended','W',40):.0f} mm", f"{maxs(R,'so6dof','W',40):.0f} mm"],
        ["TCP error, worst case, target at r=300 mm", acc("stock", 300) + " mm", acc("extended", 300) + " mm", acc("so6dof", 300) + " mm"],
        ["TCP error, worst case, target at r=420 mm", acc("stock", 420) + " mm", acc("extended", 420) + " mm", acc("so6dof", 420) + " mm"],
        ["shoulder torque at r=380, 60 g king (% of 7.4 V / 12 V stall)", tq("stock", 380), tq("extended", 380), tq("so6dof", 380)],
        ["shoulder torque at r=420", tq("stock", 420), tq("extended", 420), tq("so6dof", 420)],
        ["link bending under 3 N at the tip (estimate)", "< 0.05 mm", "< 0.1 mm", "< 0.05 mm + roll-joint play"],
        ["software", "none", "none: stock so101_follower; update IK/URDF lengths", "so101e plugin, 7th joint (ID 7), new calibration"],
        ["pi0.5 checkpoint (trained on the stock arm)", "as is", "re-fine-tune on new demos (kinematics changed)", "re-fine-tune and new action space"],
        ["wrist camera hex-nut mount", "ok", "ok (on the gripper, untouched)", "ok"],
        ["build effort", "baseline", "print 2 plates (+2 for the leader), longer cables, 12 V servos advised", "print 4 parts, +1 servo, plugin, recalibrate"],
    ]
    import textwrap
    wr = [30, 22, 34, 32]
    rows = [[textwrap.fill(c.replace("out of reach mm", "out of reach"), wr[j]) for j, c in enumerate(r)] for r in rows]
    fig, ax = plt.subplots(figsize=(17, 8.5)); ax.axis("off")
    tb = ax.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="left", colWidths=[0.25, 0.2, 0.28, 0.27])
    tb.auto_set_font_size(False); tb.set_fontsize(9.5); tb.scale(1, 3.0)
    ax.set_title("Trade-offs (extended is the only variant that adds reach)", fontsize=13)
    fig.savefig(out, dpi=110, bbox_inches="tight"); plt.close(fig)


def reach_stall(v):
    return {"7.4V": 19.5 * 0.0980665, "12V": 30 * 0.0980665}[v]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--res", default="results/arm_choice"); a = ap.parse_args()
    d = Path(a.res)
    R = json.load(open(d / "reach.json")); T = json.load(open(d / "tradeoffs.json"))
    fig_overview(R, d / "fig_overview.png"); fig_boards(d / "fig_boards.png"); fig_rz(d / "fig_reach_rz.png")
    fig_heat(R, d / "fig_heat_topdown.png"); fig_min_tilt(R, d / "fig_min_tilt.png"); fig_placement(R, d / "fig_placement.png")
    fig_accuracy(T, d / "fig_accuracy.png"); fig_tradeoffs(R, T, d / "fig_tradeoffs.png"); fig_torque(T, d / "fig_torque.png")


if __name__ == "__main__":
    main()
