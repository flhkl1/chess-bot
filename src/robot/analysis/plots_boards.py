#!/usr/bin/env python3
"""Slides for the board-size sweep (board_sizes.py): a grid of heat maps (squares x borders), a checks matrix, and the base-gap windows.

  python plots_boards.py --json results/arm_long/board_sizes.json --out results/arm_long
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

SIZES = [30.9, 35.0, 40.0, 45.0, 50.0, 55.0, 57.0]
BORDERS = [10.0, 25.0, 40.0, 51.0]
CMAP = ListedColormap(["#1a7a1a", "#4fc34f", "#ffdd57", "#ff9f40", "#d62728"])
NORM = BoundaryNorm([0, 5, 17, 35, 47, 100], CMAP.N)


def hk_nominal(s):
    target = 95.0 if s >= 50.0 else 1.67 * s
    cand = [float(round(v)) for v in np.linspace(1.35 * s, 1.95 * s, 7)] if s < 50.0 else [75.0, 80.0, 85.0, 90.0, 95.0, 100.0, 105.0]
    return min(cand, key=lambda h: abs(h - target))


def cfg(R, s, b, hk=None):
    return R["configs"].get(f"s{s:g}_b{b:g}_h{(hk_nominal(s) if hk is None else hk):g}")


def hks(R, s, b):
    return sorted(c["hk"] for c in R["configs"].values() if c["square"] == s and c["border"] == b)


def tile(ax, c):
    s, b = c["square"], c["border"]
    tl = np.array(c["tilt"], float); tl[tl < 0] = np.nan
    ax.add_patch(Rectangle((-4 * s - b, -4 * s - b), 8 * s + 2 * b, 8 * s + 2 * b, color="#c9a46a", ec="k", lw=0.5))
    img = np.where(np.isnan(tl), 90, tl)
    for f in range(8):
        for r in range(8):
            ax.add_patch(Rectangle(((f - 4) * s, (r - 4) * s), s, s, color=CMAP(NORM(img[r, f])), ec="k", lw=0.3))
    ax.plot(0, -(4 * s + c["d_nominal"]), "k^", ms=6)
    ax.set_xlim(-290, 290); ax.set_ylim(-4 * 57 - 110, 290); ax.set_aspect("equal"); ax.axis("off")


def ok_all(c):
    m = c.get("mujoco")
    return c["margin_checks"]["W"]


def grid(R, out, title):
    fig, axs = plt.subplots(len(BORDERS), len(SIZES), figsize=(19, 12))
    for i, b in enumerate(BORDERS):
        for j, s in enumerate(SIZES):
            c = cfg(R, s, b); ax = axs[i, j]
            if c is None:
                ax.axis("off"); continue
            tile(ax, c)
            mc = c["margin_checks"]; nm = c["nominal"].get("near_margin_mm")
            ax.set_title(f"{s:g} mm, border {b:g}, king {c['hk']:g}, base {c['d_nominal']:g}\n" + (" ".join(f"{n}{'+' if mc[n] else '-'}" for n in ("G", "TR", "TC")) + (f"  near {nm:g} mm" if nm is not None else "")), fontsize=7, color="#1a7a1a" if mc["W"] else "#d62728")
    cax = fig.add_axes([0.93, 0.35, 0.012, 0.3])
    cb = fig.colorbar(matplotlib.cm.ScalarMappable(norm=NORM, cmap=CMAP), cax=cax, ticks=[2.5, 11, 26, 41, 73]); cb.ax.set_yticklabels(["<=2 deg", "<=15", "<=30", "<=45", "unreachable"])
    fig.suptitle(title, fontsize=12)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def matrix(R, out, title):
    cols = ["G (grasp <= 15 deg)\nall kings in range", "TR (castling carry)\nall kings in range", "TC (clock, tray,\nqueen holder)", "tallest king that\npasses (mm)", "near margin (mm)\nnominal king", "self-collision\nclearance (mm)", "pieces: start (info)\n(64 = all free)", "pieces: full board\n(info, worst king)", "kinematics + self-\ncollision, all kings"]
    rows = [(s, b) for s in SIZES for b in BORDERS]
    fig, ax = plt.subplots(figsize=(12.5, 0.21 * len(rows) + 2.4))
    ax.set_xlim(0, len(cols)); ax.set_ylim(len(rows), 0); ax.axis("off")
    for j, cn in enumerate(cols):
        ax.text(j + 0.5, -0.4, cn, ha="center", va="bottom", fontsize=7.5)
    for i, (s, b) in enumerate(rows):
        hs = hks(R, s, b); cs = [cfg(R, s, b, h) for h in hs]
        ax.text(-0.05, i + 0.5, f"{s:g} mm, border {b:g}  (kings {hs[0]:g}-{hs[-1]:g})", ha="right", va="center", fontsize=7.5)
        if not cs:
            continue
        G = all(c["margin_checks"]["G"] for c in cs); TR = all(c["margin_checks"]["TR"] for c in cs); TC = all(c["margin_checks"]["TC"] for c in cs)
        passing = [c["hk"] for c in cs if c["margin_checks"]["W"]]
        tallest = max(passing) if passing else None
        nom = cfg(R, s, b); nm = nom["nominal"].get("near_margin_mm")
        mjs = [c["mujoco"] for c in cs if c.get("mujoco")]
        vals = [G, TR, TC, tallest is not None and tallest >= hs[-1], nm is not None and nm >= 10, None, None, None, None]
        txt = ["", "", "", "-" if tallest is None else f"{tallest:g}" + ("" if tallest >= hs[-1] else f" (of {hs[-1]:g})"), "-" if nm is None else f"{nm:g}", "", "", "", ""]
        if mjs:
            sc = min((m_["self_clearance_mm"] if not m_["self_clearance_capped"] else 50.0) for m_ in mjs)
            vals[5] = sc >= 5; txt[5] = f"{sc:g}"
            ns = min(m_["pieces_start_free"] for m_ in mjs); nc = min(m_["pieces_crowd_free"] for m_ in mjs)
            vals[6] = ns == 64; txt[6] = f"{ns}/64"
            vals[7] = nc == 64; txt[7] = f"{nc}/64"
        vals[8] = all(c["margin_checks"]["W"] for c in cs) and (vals[5] is None or vals[5])      # pieces columns are informational (fixed-roll cylinder model)
        for j, v in enumerate(vals):
            col = "#dddddd" if v is None else ("#7ed37e" if v else "#f08080")
            if j in (6, 7) and v is False and mjs:
                n_ = ns if j == 6 else nc
                col = "#ffd966" if n_ >= 56 else "#f4b183"     # informational: squares blocked in the fixed-roll cylinder check (the mesh planner turns the jaw heading)
            ax.add_patch(Rectangle((j + 0.04, i + 0.06), 0.92, 0.88, color=col))
            if txt[j]:
                ax.text(j + 0.5, i + 0.5, txt[j], ha="center", va="center", fontsize=6.5)
        if i % 4 == 3:
            ax.axhline(i + 1, color="k", lw=0.4)
    fig.suptitle(title, fontsize=11)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def vs_king(R, out, title):
    """Margins as a function of king height: near-square reach margin (top) and the usable base-distance window (bottom), one panel per square size."""
    fig, axs = plt.subplots(2, len(SIZES), figsize=(3.0 * len(SIZES), 6.8), sharex="col")
    cols = {10.0: "#9467bd", 25.0: "#1f77b4", 40.0: "#2ca02c", 51.0: "#d62728"}
    for j, s in enumerate(SIZES):
        for b in BORDERS:
            hs = hks(R, s, b)
            win = b in (25.0, 51.0)                                   # borders 10, 25 and 40 mm have the same window (floor 100 mm); show 25 and 51
            nm = [cfg(R, s, b, h)["nominal"].get("near_margin_mm") for h in hs]
            axs[0, j].plot(hs, [np.nan if v is None else v for v in nm], "o-", ms=3, color=cols[b], label=f"border {b:g}")
            lo = [(cfg(R, s, b, h)["window"][0][0] if cfg(R, s, b, h)["window"] else np.nan) for h in hs]
            hi = [(cfg(R, s, b, h)["window"][-1][1] if cfg(R, s, b, h)["window"] else np.nan) for h in hs]
            bad = [h for h in hs if not cfg(R, s, b, h)["margin_checks"]["W"]]
            for h in bad:
                axs[0, j].plot(h, 0, "rx", ms=7)
            if not win:
                continue
            axs[1, j].fill_between(hs, lo, np.minimum(hi, 330), color=cols[b], alpha=0.25 if b != 51.0 else 0.4, lw=0)
            axs[1, j].plot(hs, np.minimum(hi, 330), color=cols[b], lw=1)
        axs[0, j].axhline(10, color="gray", ls=":", lw=1); axs[0, j].set_title(f"{s:g} mm squares", fontsize=9); axs[0, j].set_ylim(0, 62)
        axs[1, j].set_xlabel("king height (mm)", fontsize=8); axs[1, j].set_ylim(90, 335); axs[0, j].grid(alpha=0.3); axs[1, j].grid(alpha=0.3)
        axs[1, j].axvline(hk_nominal(s), color="k", lw=0.8, ls="--")
    axs[0, 0].set_ylabel("near-square reach margin (mm)"); axs[1, 0].set_ylabel("base distance window (mm)")
    axs[0, -1].legend(fontsize=7, loc="upper right")
    fig.suptitle(title, fontsize=11)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--json", nargs="+", required=True); ap.add_argument("--out", default="results/arm_long"); ap.add_argument("--rule", choices=("old", "new"), default="old")
    a = ap.parse_args()
    R = None
    for j in a.json:
        d = json.loads(Path(j).read_text())
        if R is None:
            R = d
        else:
            R["configs"].update(d["configs"])
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    sfx = "" if a.rule == "old" else "_new"
    grid(R, out / f"fig_board_sizes_grid{sfx}.png", "Long arm (+140/+150, lift >= -58 deg) across board sizes at the nominal king (FIDE 95 mm on 50-57 mm squares, 1.67 x square below): smallest tilt that grasps pawn AND king. Triangle = pan axis")
    matrix(R, out / f"fig_board_sizes_checks{sfx}.png", "Checks per board (green = pass for every king height in the realistic range, with the +-10 mm / +-1 deg placement margin)")
    vs_king(R, out / f"fig_board_sizes_vs_king{sfx}.png", "Margins as a function of king height (dashed = nominal king; red x = fails the checks; dotted = 10 mm)")


if __name__ == "__main__":
    main()
