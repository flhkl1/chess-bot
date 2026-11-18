"""Slides for docs/ANTI_TIP.md (issue #61): candidate table, PASS table + free-body diagram + two-method agreement, drawings.  python antitip_figs.py"""
from __future__ import annotations

import ast
import json
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyArrowPatch, Circle

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import RESULTS                       # noqa: E402

OUT = RESULTS / "stability"
INK, RED, GRN, BLU, GRY, AMB = "#1f2933", "#c8553d", "#2f7d4f", "#2a6f97", "#8d99a6", "#b7791f"
OKC, BADC, MIDC = "#dcefe2", "#f6d9d2", "#f8ecc9"


def table(ax, rows, cols, colors, widths=None, fs=8.2, scale=1.55, rowlab=None):
    t = ax.table(cellText=rows, colLabels=cols, rowLabels=rowlab, loc="upper center", cellLoc="center")
    t.auto_set_font_size(False); t.set_fontsize(fs); t.scale(1, scale)
    for (i, j), c in t.get_celld().items():
        c.set_edgecolor("white")
        if i == 0:
            c.set_facecolor("#e8edf2"); c.set_text_props(weight="bold", fontsize=fs)
        elif j >= 0:
            c.set_facecolor(colors[i - 1][j])
        if widths and j >= 0 and j < len(widths):
            c.set_width(widths[j])
    return t


def slide1(R):
    fig = plt.figure(figsize=(13.33, 7.5), dpi=120)
    fig.text(0.03, 0.95, "Anti-tip: candidates, smallest change first (arm +140/+150, follower and leader)", fontsize=16.5, weight="bold", color=INK)
    fig.text(0.03, 0.915, "SF 2 operating / static / hand, 1.5 faults; pull per fastener vs capacity. Full pose grid + real trajectories; 4 of 11 cases show the governing numbers.", fontsize=9.5, color=GRY)
    P = R["plates"]; S = R["sheets"]
    mx = lambda d, k="req": max(v[k] for v in d.values())
    npass = lambda d: sum(v["PASS"] for v in d.values())
    k1 = R["limits"]["max_reach_mm_for_static_SF2"]
    rows = [
        ["K0  plate free-standing", "nothing", "0", "static SF 0.41, stall 0.04, e7-e5 tips in 64% of frames", "FAIL"],
        ["K1  operating limits only", "software limits", "0", f"static SF>=2 only for reach <= {k1} mm (board needs 560);\nservo torque cap would have to be <= 2% of stall", "FAIL (proof)"],
        ["K2  ballast on the plate", "kg of lead / steel", "1", "> 200 kg (sliding at mu 0.3 and tipping both)", "FAIL"],
        ["K3  2 rear C-clamps 500 N", "2 clamps (~20 USD)", "2", f"fastener pull up to {mx(P['K3b 2 rear C-clamps (500 N)']):.0f} N vs 500 N (lever 20 mm)", "FAIL"],
        ["K3c 4 clamps at a desk corner", "4 clamps (~40 USD)", "4", f"worst {mx(P['K3c desk corner: 2 rear + 2 side C-clamps (500 N)']):.0f} N vs 500 N (leader yank 90 N)", "FAIL (1 case)"],
        ["K4a 4 corner #8 screws (250 N)", "4 screws (~1 USD)", "4 + 4 pilot holes", f"worst {mx(P['K4a 4 corner #8 wood screws']):.0f} N vs 250 N (yank; dynamic 250-306)", "FAIL (yank)"],
        ["K4b 4 corner M4 inserts/T-nuts (600 N)", "4 inserts+bolts (~8 USD)", "4 holes, 4 inserts, 4 bolts", f"worst {mx(P['K4b 4 corner M4 inserts']):.0f} N quasi-static, 306 N dynamic yank (sim) vs 600 N", "PASS  SF 2.0"],
        ["K5  sheet 700x800x18 + 4 edge clamps", "ply 30 + 4 clamps 40 USD", "lay sheet, 4 clamps", f"worst {mx(S['single 700x800 + 4 edge C-clamps 500 N']):.0f} N vs 500 N; sheet alone slides (SF 0.04-0.4)", "PASS  SF 3+"],
        ["K6  2-robot sheet 800x800 + 4 clamps", "ply 35 + 4 clamps 40 USD", "lay sheet, 4 clamps", f"worst {mx(S['two-robot 800x800 + 4 edge C-clamps 500 N']):.0f} N vs 500 N; 2 rear clamps fail (4600 N)", "PASS  SF 3+"],
        ["K7  lighter links", "reprint", "-", "static only; stall / hand / yank loads unchanged (servo-limited)", "FAIL"],
    ]
    col = [[MIDC if "partial" in r[4] else (OKC if r[4].startswith("PASS") else BADC)] * 5 for r in rows]
    ax = fig.add_axes([0.02, 0.10, 0.96, 0.78]); ax.axis("off")
    table(ax, rows, ["candidate", "parts", "user steps", "numbers (worst of 11 follower + leader cases)", "verdict"], col, widths=[0.24, 0.19, 0.16, 0.30, 0.11], fs=8.8, scale=2.6)
    fig.text(0.03, 0.045, "Recommendation: lab bench = 250x250x12 plate + 4 corner M4 inserts/T-nuts (#10x50 screws only if the leader yank <= 60 N).", fontsize=10.5, color=INK, weight="bold")
    fig.text(0.03, 0.015, "Classroom table (no screws) = ONE 18 mm ply sheet per robot or shared, + 4 desk-edge C-clamps (front AND rear edge).", fontsize=9.5, color=INK, weight="bold")
    fig.savefig(OUT / "antitip_slide1_candidates.png"); plt.close(fig)


def cellf(v, kind):
    if kind == "free":
        return f"SF {min(v['SF'], 99):.2f}"
    return f"{v['req']:.0f}/{v['cap']:.0f} N"


def slide2(R):
    fig = plt.figure(figsize=(13.33, 7.5), dpi=120)
    fig.text(0.03, 0.95, "PASS table (quasi-static wrench model) and the independent free-base MuJoCo check", fontsize=16.5, weight="bold", color=INK)
    P = R["plates"]; S = R["sheets"]
    cols = [("plate\nfree", P["K0 free-standing"], "free"), ("plate + 2 rear\nC-clamps 500", P["K3b 2 rear C-clamps (500 N)"], "h"), ("plate + 4 corner\n#8 screws 250", P["K4a 4 corner #8 wood screws"], "h"),
            ("plate + 4 corner\nM4 inserts 600", P["K4b 4 corner M4 inserts"], "h"), ("sheet 700x800\nfree", S["single 700x800 + free-standing"], "free"), ("sheet 700x800 +\n4 edge clamps 500", S["single 700x800 + 4 edge C-clamps 500 N"], "h")]
    keys = list(P["K0 free-standing"].keys())
    short = {"follower: static": "follower static far reach (2)", "follower: operating e7-e5": "follower e7-e5 (2)", "follower: operating AlphaZero": "follower AlphaZero (2)",
             "follower: IK-limit accel (AMAX, torque-capped)": "follower IK-limit accel (2)", "follower: stall-bound accel": "follower stall-bound accel (2)", "follower: blocked TCP / stall (fault)": "follower blocked TCP (1.5)",
             "follower: collision stall": "follower collision stall (2)", "follower: human 30 N push/pull": "follower human 30 N (2)", "leader: static": "leader static (2)", "leader: hand 30 N": "leader hand 30 N (2)", "leader: yank 90 N peak": "leader yank 90 N (1.5)"}
    rows = [[cellf(c[1][k], c[2]) for c in cols] for k in keys]
    colr = [[OKC if c[1][k]["PASS"] else BADC for c in cols] for k in keys]
    ax = fig.add_axes([0.20, 0.36, 0.78, 0.56]); ax.axis("off")
    table(ax, rows, [c[0] for c in cols], colr, fs=8, scale=1.5, rowlab=[short[k] for k in keys])
    fig.text(0.03, 0.335, "Cells: free = min(tipping, sliding) SF; hold-downs = required pull per fastener / capacity (mu 0.3, pan axis 45 mm from the plate front edge). Sim yank peak (dynamic) on M4 inserts: 306 N of 600 N.", fontsize=8, color=GRY)
    # agreement bars
    ramp = json.load(open(OUT / "freebase_ramp.json"))["ramp"]
    ax1 = fig.add_axes([0.06, 0.07, 0.40, 0.22]); lab = [f"{r['set'][:3]} {r['edge'][:2]}" for r in ramp if "sim_screw_max_tension_N" in r]
    qs = [r["qs_tension_N"] for r in ramp if "sim_screw_max_tension_N" in r]; sm = [r["sim_screw_max_tension_N"] for r in ramp if "sim_screw_max_tension_N" in r]
    x = np.arange(len(lab)); ax1.bar(x - 0.2, qs, 0.4, color=BLU, label="quasi-static"); ax1.bar(x + 0.2, sm, 0.4, color=AMB, label="free-base MuJoCo")
    ax1.set_xticks(x, lab, fontsize=7); ax1.set_ylabel("screw pull at 0.9 x stall (N)", fontsize=8); ax1.legend(frameon=False, fontsize=7.5); ax1.set_title("worst stall / hand samples per tipping edge: pull per screw", fontsize=8.5)
    ax2 = fig.add_axes([0.55, 0.07, 0.40, 0.22]); ax2.axis("off")
    tj = json.load(open(OUT / "freebase_traj.json"))
    lines = ["free-base sim vs quasi-static (plate, mu 0.3):"]
    for r in tj:
        c = r["case"]
        if "e7-e5" in c or "AlphaZero" in c:
            lines.append(f"{c[:42]:42s} " + (f"lifted {r['sim_frac_time_lifted']*100:.0f}% of time (qs: SF<1 in {r['qs_frac_frames_SF_lt_1']*100:.0f}% of frames)" if "free" in c else f"screw pull {r['sim_max_tension_N']:.1f} N (qs {r['qs_max_tension_N']:.1f} N), slip {r['sim_slip_mm']:.2f} mm"))
        elif "power" in c:
            lines.append(f"{c[:42]:42s} " + (f"lifts {r['sim_max_lift_mm']:.0f} mm, slides {r['sim_slip_mm']:.0f} mm" if "free" in c else f"screw pull {r['sim_max_tension_N']:.0f} N, lift {r['sim_max_lift_mm']:.2f} mm"))
    ax2.text(0, 1, "\n".join(lines), fontsize=7.6, va="top", family="monospace", color=INK)
    fig.savefig(OUT / "antitip_slide2_pass.png"); plt.close(fig)


def slide3():
    fig = plt.figure(figsize=(13.33, 7.5), dpi=120)
    fig.text(0.03, 0.95, "Free-body diagram and drawings (mm)", fontsize=16.5, weight="bold", color=INK)
    ax = fig.add_axes([0.02, 0.50, 0.50, 0.42]); ax.set_xlim(-0.30, 0.85); ax.set_ylim(-0.08, 0.50); ax.set_aspect("equal"); ax.axis("off")
    ax.add_patch(Rectangle((-0.5, -0.08), 1.6, 0.07, color="#e9e3d6")); ax.add_patch(Rectangle((-0.205, -0.012), 0.25, 0.012, color="#caa56a"))
    ax.add_patch(Rectangle((-0.02, 0.0), 0.08, 0.05, color=GRY))
    O = np.array([0.0, 0.062]); e = np.array([0.22, 0.27]); w = np.array([0.50, 0.07]); ax.plot([O[0], e[0], w[0]], [O[1], e[1], w[1]], "-o", color=INK, lw=3.5, ms=6)
    def arrow(p, q, c, lab, dx=0.0, dy=0.0, ha="left"):
        ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=12, color=c, lw=1.7)); ax.text(q[0] + dx, q[1] + dy, lab, color=c, fontsize=8, ha=ha)
    arrow((e[0], e[1]), (e[0], e[1] - 0.09), INK, "arm + payload 7 N", 0.015, 0.06)
    arrow((w[0], w[1] - 0.10), (w[0], w[1] - 0.01), RED, "F_tcp: stall / human 30 N / hand", 0.02, -0.075)
    arrow((-0.185, 0.0), (-0.185, 0.12), BLU, "R rear", -0.01, 0.01, "right"); arrow((0.025, 0.12), (0.025, 0.0), BLU, "R front", 0.012, 0.06)
    arrow((-0.08, -0.06), (-0.08, -0.014), GRN, "N + friction", 0.015, -0.035)
    ax.annotate("", xy=(-0.185, 0.17), xytext=(0.025, 0.17), arrowprops=dict(arrowstyle="<->", color=GRY)); ax.text(-0.08, 0.18, "screw rows 210 mm apart, 230 mm from the far edge", fontsize=8, color=GRY, ha="center")
    ax.text(-0.28, 0.46, "wrench of the arm on the base at the pan axis (F_a, M_a);\nplate weight 4.4 N; hold-downs R_i act only downward (unilateral), pad / screw shear\nresists sliding; tipping about each of the 4 edges is checked.", fontsize=8, va="top", color=INK)
    # plate top view (front = up; pan axis 45 mm from the front edge)
    ax2 = fig.add_axes([0.55, 0.50, 0.20, 0.40]); ax2.set_xlim(-140, 140); ax2.set_ylim(-140, 150); ax2.set_aspect("equal"); ax2.axis("off")
    ax2.add_patch(Rectangle((-125, -125), 250, 250, fill=False, ec=INK, lw=1.5)); ax2.add_patch(Rectangle((-55, 80 - 61), 110, 87, fill=False, ec=GRY, ls="--"))
    for sx in (-1, 1):
        for sy in (-1, 1):
            ax2.add_patch(Circle((sx * 105, sy * 105), 5, color=RED))
    ax2.plot(0, 80, "k+", ms=10); ax2.text(8, 84, "pan axis", fontsize=7); ax2.text(0, 128, "front (board side), 55-68 mm to the playing area", ha="center", fontsize=6.5)
    th = np.linspace(np.pi, 2 * np.pi, 60); ax2.plot(80 * np.cos(th), 80 + 80 * np.sin(th), color=AMB, ls=":"); ax2.text(0, 80 - 92, "spring strut sweep R80", ha="center", fontsize=6.5, color=AMB)
    ax2.text(0, -137, "4 hold-downs 20 mm from the corners (red)", ha="center", fontsize=6.5); ax2.set_title("plate 250 x 250 x 12 (top view)", fontsize=8.5)
    # sheet top view (arm direction up)
    ax3 = fig.add_axes([0.76, 0.48, 0.22, 0.44]); ax3.set_xlim(-420, 420); ax3.set_ylim(-420, 400); ax3.set_aspect("equal"); ax3.axis("off")
    ax3.add_patch(Rectangle((-400, -350), 800, 700, fill=False, ec=INK, lw=1.5))
    bx = -350 + 52 + 113
    ax3.add_patch(Rectangle((-100 - 228, bx), 456, 456, color="#cdb78a", alpha=0.6)); ax3.text(-100, bx + 228, "board 456 (+ border)\nclock / trays to the right", ha="center", fontsize=7)
    ax3.plot(-100, -350 + 52, "k+", ms=10); ax3.add_patch(Rectangle((-155, -350 + 52 - 61), 110, 87, fill=False, ec=GRY, ls="--")); ax3.text(-100, -350 + 52 - 8, "pan", ha="center", fontsize=6.5)
    for (cx, cy) in ((-250, -350 + 20), (250, -350 + 20), (-250, 350 - 20), (250, 350 - 20)):
        ax3.add_patch(Rectangle((cx - 25, cy - 20), 50, 40, color=RED))
    ax3.text(0, 362, "front desk edge: 2 C-clamps", ha="center", fontsize=7); ax3.text(0, -378, "rear desk edge: 2 C-clamps", ha="center", fontsize=7); ax3.set_title("sheet 700 x 800 x 18 (single robot)", fontsize=8.5)
    txt = ("CUT LIST / BOM (prices approximate, no vendor links verified)\n"
           "A  plate: 250 x 250 x 12 ply (exists), 4 x o5.5 holes 20 mm from each corner, countersunk. Fasteners per corner: M4 T-nut or threaded insert in an 18 mm ply bench + M4x40 bolt + o12 washer (cap ~600 N), or #10 x 50 screw (4.8 mm, >= 30 mm thread, ~450 N).\n"
           "B  sheet, single robot: 700 (along the arm) x 800 x 18 birch ply (6.0 kg), 4 locating cleats 6 x 12 x 40 for the board, 4 screw C-clamps >= 100 mm (hand-tight 500 N, throat >= 50 mm), pads 20-120 mm in from the edge at y = +-250.\n"
           "C  sheet, two robots facing: 800 x 800 x 18 (6.9 kg), robots 52 mm in from opposite edges, pan axes 682 mm apart at gap 113 mm; the same 4 clamps.\n"
           "Print parts: none (a printed edge hook, <= 120 x 60 mm, fits the 250 x 210 bed, optional). Spring strut sweep 80 mm behind the pan axis: nearest screw at 108 mm.")
    fig.text(0.03, 0.42, txt, fontsize=9.2, va="top", color=INK, wrap=True)
    fig.savefig(OUT / "antitip_slide3_drawings.png"); plt.close(fig)


if __name__ == "__main__":
    R = json.load(open(OUT / "antitip_designs.json"))
    slide1(R); slide2(R); slide3()
