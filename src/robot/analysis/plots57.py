#!/usr/bin/env python3
"""Deck figures for the 57 mm study. Reads the JSON/NPZ files written by options57.py, refine_links.py, rail.py, gantry.py, riser_sweep.py,
heat_options.py, collide.py, torques.py, fea_links.py, stability.py.   python plots57.py --res results/arm_57mm"""
import argparse
import glob
import json
import sys
import textwrap
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.patches import Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chain  # noqa: E402
import kin  # noqa: E402
import reach  # noqa: E402

kin.Z0_MM = -300
STALL12, STALL74 = 30 * 0.0980665, 19.5 * 0.0980665
C = {"extended": "#dd8452", "ext100": "#8172b3", "ext125": "#c44e52", "stock": "#4c72b0"}


def load(d, name):
    p = Path(d) / name
    return json.load(open(p)) if p.exists() else None


def table(ax, rows, widths, wraps, fs=9, scale=2.6, hl=None):
    rows = [[textwrap.fill(str(c), wraps[j]) for j, c in enumerate(r)] for r in rows]
    ax.axis("off")
    t = ax.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="left", colWidths=widths)
    t.auto_set_font_size(False); t.set_fontsize(fs); t.scale(1, scale)
    for j in range(len(rows[0])):
        t[(0, j)].set_facecolor("#e8e8e8")
    for i in (hl or []):
        for j in range(len(rows[0])):
            t[(i, j)].set_facecolor("#ffe9b0")
    return t


def fig_overview(d, out):
    A = load(d, "all_green.json") or {}; G2 = load(d, "all_green_stations.json") or {}
    fig = plt.figure(figsize=(16, 8.2))
    ax = fig.add_axes([0.02, 0.03, 0.45, 0.92]); ax.axis("off")
    txt = ("57 mm squares ALL GREEN (every square <= 15 deg, pawn + king):\n"
           "YES, by lengthening the links only. Stock stays the default.\n\n"
           "  Minimum change: upper-arm + forearm extension\n"
           "    dU + dF >= 250 mm beyond stock (dU >= 100, dF >= 50)\n"
           "  CHOSEN 'long' = +125 / +125 (upper arm 267 mm, forearm 256 mm;\n"
           "    joint spans 239 / 260 mm): all-green up to 59 mm squares,\n"
           "    base 60-82 mm from the board, mid-side.\n"
           "  Fallback (<= 30 deg): dU + dF >= 225 mm, +112.5 / +112.5.\n"
           "  Today's Extended (+50/+50): 44/64 green; all-green <= 40 mm.\n\n"
           "  Same on the 12 V servo: shoulder 2.57 N.m peak, 2.03 RMS\n"
           "    (SF 1.14) -> a shoulder gravity spring is required\n"
           "    (50%: 1.67, SF 1.8); the LEADER needs it too (1.86 N.m).\n"
           "  Appendix (not needed): boom rail, two stations, extra joint.")
    ax.text(0, 1, txt, va="top", family="monospace", fontsize=10)
    ax = fig.add_axes([0.55, 0.14, 0.43, 0.76])
    labels = ["today\nExtended", "side depth\nrail", "lateral\nrail", "two\nstations", "boom rail\n120 mm", "joint +\n130 mm", "links\n+115", "links\n+125"]
    vals = [A.get("extended_W15", 40), A.get("side_rail_W15", 44), G2.get("lateral_rail_W15", 44), G2.get("stations_noTC_15", A.get("stations_W15", 52)),
            A.get("boom135_W15", 57), A.get("c_L130_W15", 57), A.get("a_E130_W15", 57), A.get("a_E150_W15", 59)]
    cols = ["#dd8452", "#8c8c8c", "#8c8c8c", "#55a868", "#55a868", "#8172b3", "#c44e52", "#c44e52"]
    b = ax.bar(range(len(vals)), vals, color=cols)
    for r_, v in zip(b, vals):
        ax.text(r_.get_x() + r_.get_width() / 2, v + 0.5, f"{v:.0f}", ha="center", fontsize=9)
    ax.axhline(57, color="k", ls="--"); ax.text(len(vals) - 0.5, 57.6, "57 mm target", ha="right", fontsize=9)
    ax.set_xticks(range(len(vals))); ax.set_xticklabels(labels, fontsize=8); ax.set_ylim(30, 66)
    ax.set_ylabel("largest ALL-GREEN square size, mm (<= 15 deg, pawn + king,\ncarry over a king; tray/clock placed next to each station)")
    ax.set_title("Largest all-green board by option")
    fig.savefig(out, dpi=105); plt.close(fig)


def fig_options_table(d, out):
    S = load(d, "spring.json") or {}
    rows = [["option", "57 mm all-green?", "follower build", "leader counterpart", "mass / torque (12 V stall 2.94 N.m)", "accuracy, IK, software", "collisions with pieces (MuJoCo)"],
            ["today: Extended +50/+50", "NO: 44/64 green; all-green up to 40 mm", "2 plates, 12 V servos on shoulder + elbow", "2 plates (+5.5 h, 155 g)", "shoulder 1.83 peak / 1.36 RMS (SF 1.6)", "reference", "reference"],
            ["a: longer links, stock +125 per link (FINAL)", "YES (59 mm limit); +115 = bare minimum", "2 plates 267 / 256 mm (stock section ~8 h, 232 g per arm; thin-rail 6.8 h, 199 g), 12 V servos, shoulder gravity spring, base 250x250 mm + 2 clamps", "same 2 plates; shoulder spring (leader 1.86 N.m); 1/345 servos on shoulder + elbow", f"+0.07 kg (arm 0.67 kg); shoulder 2.57 peak / 2.03 RMS (SF 1.14); 50% spring: {S.get('ext125_57', {}).get('peak_f50', 1.67):.2f} (SF {S.get('ext125_57', {}).get('sf12_f50', 1.76):.1f})", "worst-case error 14.8 mm at r=540 (RMS 7.9); IK: change 2 lengths; no software", "start 98%, crowded 87.5% of squares free at <= 45 deg"],
            ["b1: depth rail beside the board", "NO (48/64): far files at 60 deg", "rail 800 mm + carriage + motor ~$100-150", "automatic by IK or pedal", "as Extended", "7th axis", "n/a"],
            ["b2: depth rail behind White's edge, table level", "NO: no travel works", "as b1", "as b1", "as Extended", "7th axis", "n/a"],
            ["b3: overhead boom rail over the board, 135-150 mm high, 120-130 mm travel", "YES (57 mm at 15 deg); base overhangs rank 1", "post + 400 mm boom (2040 extrusion) + carriage + motor ~$100-150, base height +~0.14 m: tipping moment x1.4", "none if the rail follows the end-effector (IK) or pedal", "as Extended: 1.83 peak (SF 1.6)", "7th axis in IK and in the VLA state; 2 mm base play = 2 mm error", "start 97%, crowded 89% at <= 30 deg"],
            ["c: extra joint + link (user idea)", "YES at +130 mm link: same as longer links", "+1 STS3215 (12 V ~$20), +75 g, 7 servos", "+1 link + joint with an STS3215 encoder + 7-joint config", "heavier than the same-length links: shoulder +8%", "7-DoF IK with a posture rule; new follower + leader config + calibration", "as (a)"],
            ["d: raised base / board", "NO", "riser", "none", "tipping up", "-", "-"],
            ["e: longer fingers / tool", "NO (worse)", "long jaws", "match the handle", "tool lever", "-", "-"],
            ["f: two stations / two arms", "YES (57 mm vertical)", "second Extended follower (6 servos ~$85-120, 232 g PLA) + mount", "none (one leader, software switch)", "as Extended", "2 arms, hand-off squares, 2x calibration, the VLA must drive 2 arms", "hand-off adds moves; arms must not collide"]]
    fig, ax = plt.subplots(figsize=(20, 11))
    table(ax, rows, [0.12, 0.11, 0.19, 0.14, 0.15, 0.16, 0.12], [20, 18, 34, 26, 30, 28, 22], fs=8, scale=3.5, hl=[2])
    ax.set_title("Options for 57 mm all-green: follower, leader, torque, accuracy, collisions (costs are estimates: PLA ~$20/kg, STS3215 ~$14-20)", fontsize=11)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def fig_frontier(d, out):
    F = load(d, "frontier.json"); T = load(d, "frontier_torque.json")
    g = sorted({r["dU"] for r in F}); fig, axs = plt.subplots(1, 2, figsize=(16, 7))
    ax = axs[0]
    for r in F:
        col = "#2ca02c" if r["W15_57"] else ("#ffdd57" if r["W30_57"] else "#d9d9d9")
        ax.add_patch(Rectangle((r["dF"] - 12.5, r["dU"] - 12.5), 25, 25, color=col, ec="w"))
        ax.text(r["dF"], r["dU"], f"{r['smax15']:.0f}", ha="center", va="center", fontsize=7)
    ax.plot([0, 250], [250, 0], "k--", lw=1); ax.text(175, 62, "dU + dF = 250 mm", rotation=-45, fontsize=9)
    ax.plot(125, 125, "r*", ms=16); ax.annotate("LONG (125, 125): 59 mm all-green", (125, 125), (115, 235), arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax.plot(0, 0, "bs", ms=9); ax.annotate("short = stock", (0, 0), (12, -9), fontsize=9)
    ax.plot(50, 50, "o", color="darkorange", ms=9); ax.annotate("Extended (planned)", (50, 50), (62, 58), fontsize=9)
    ax.set_xlim(-15, 265); ax.set_ylim(-15, 265); ax.set_aspect("equal")
    ax.set_xlabel("forearm extension dF beyond stock, mm"); ax.set_ylabel("upper-arm extension dU beyond stock, mm")
    ax.set_title("57 mm: green = all squares <= 15 deg (+carry, tray, clock); yellow = <= 30 deg only; grey = no.\nNumbers: largest all-green square size, mm", fontsize=9)
    ax = axs[1]
    for r in T:
        if r["W15"]:
            ax.scatter(r["dU"] + r["dF"], r["shoulder_lift_Nm"], c="#2ca02c", s=18)
        elif r["W30"]:
            ax.scatter(r["dU"] + r["dF"], r["shoulder_lift_Nm"], c="#ffdd57", s=18)
        else:
            ax.scatter(r["dU"] + r["dF"], r["shoulder_lift_Nm"], c="#aaaaaa", s=18)
    ax.axhline(STALL12, color="purple", ls="--"); ax.text(10, STALL12 + 0.04, "12 V stall 2.94 N.m", color="purple", fontsize=8)
    ax.axhline(STALL74, color="r", ls="--"); ax.text(10, STALL74 + 0.04, "7.4 V stall 1.91", color="r", fontsize=8)
    ax.set_xlabel("total extension dU + dF, mm"); ax.set_ylabel("static shoulder torque, arm stretched horizontally, 60 g king (N.m, +10%)")
    ax.set_title("Added shoulder torque depends on the TOTAL length, hardly on the split (+-0.04 N.m)\nall-green needs dU+dF >= 250 mm: 2.5 N.m static, 85% of the 12 V stall", fontsize=9); ax.grid(True, lw=0.3)
    fig.savefig(out, dpi=100); plt.close(fig)


def fig_rz(d, out):
    fig, axs = plt.subplots(1, 2, figsize=(16, 6.5), sharey=True)
    cfgs = [("extended", chain.Cfg("extended", du=0.05, df=0.05)), ("ext100", chain.Cfg("e100", du=0.10, df=0.10)), ("ext125", chain.Cfg("e125", du=0.125, df=0.125))]
    for ax, tau in zip(axs, (30, 15)):
        for nm, cfg in cfgs:
            M = chain.reach_map(cfg, tau, step_deg=0.5)
            ax.contour(np.arange(M.shape[1]) + kin.R0_MM, np.arange(M.shape[0]) + kin.Z0_MM, M.astype(float), [0.5], colors=[C[nm]], linewidths=2)
            ax.plot([], [], color=C[nm], label={"extended": "Extended (+50)", "ext100": "stock +100/link", "ext125": "stock +125/link"}[nm])
        h = reach.heights(57.0); far = np.hypot(7.5 * 57 + 60, 3.5 * 57)
        for z, nm in ((h["g_pawn"], "pawn grasp"), (h["g_king"], "king grasp"), (h["zt_small"], "carry a pawn over a king"), (h["zt_all"], "carry a king")):
            ax.axhline(z, color="0.6", ls=":", lw=1); ax.text(5, z + 3, nm, fontsize=8, color="0.35")
        ax.axvline(far, color="k", ls="--"); ax.text(far - 6, 330, "far corner, 57 mm board,\nbase 60 mm behind", fontsize=8, ha="right", va="top")
        ax.set_xlim(0, 760); ax.set_ylim(0, 340); ax.set_xlabel("r from the pan axis, mm"); ax.set_title(f"TCP reach, approach axis within {tau} deg of vertical")
        ax.grid(True, lw=0.3)
    axs[0].set_ylabel("TCP height above the table, mm"); axs[0].legend(loc="upper left")
    fig.suptitle("Why 57 mm needs more reach: the far corner at carry height sits outside the Extended arm's envelope")
    fig.savefig(out, dpi=100); plt.close(fig)


def fig_rails(d, out):
    Rr = load(d, "rail.json"); G = load(d, "gantry.json")
    fig, axs = plt.subplots(1, 2, figsize=(16, 6.5))
    ax = axs[0]
    for kind, ls in (("A", "-"), ("B", "--")):
        for tau, col in ((30, "#4c72b0"), (45, "#dd8452")):
            r = [x for x in Rr if x["arm"] == "extended" and x["kind"] == kind and x["tau"] == tau]
            ax.plot([x["T"] for x in r], [x["smax"] for x in r], ls, marker="o", color=col, label=f"{'lateral rail (near side)' if kind == 'A' else 'depth rail beside the board'}, <= {tau} deg")
    ax.axhline(57, color="k", ls=":"); ax.set_xlabel("rail half-travel, mm"); ax.set_ylabel("largest workable square, mm"); ax.set_ylim(36, 66); ax.legend(fontsize=8); ax.grid(True, lw=0.3)
    ax.set_title("Table-level rails with the Extended arm: no travel gets 57 mm")
    ax = axs[1]; ax.axis("off")
    rows = [["layout", "tilt", "travel for 57 mm", "pan-axis range (y, board centre = 0; edge = -228)"]]
    for g in G:
        rows.append([f"{g['kind']}" + (f" H={g['H']}" if g["H"] else ""), f"{g['tau']} deg", "none" if g["travel_mm"] is None else f"{g['travel_mm']:.0f} mm", "-" if g["y0"] is None else f"{g['y0']:.0f} ... {g['y1']:.0f}"])
    table(ax, rows, [0.28, 0.12, 0.2, 0.4], [26, 10, 18, 40], fs=8, scale=1.6)
    ax.set_title("Depth rails: beside the board (side), behind White's edge (behind), overhead boom over the board (boom)", fontsize=9)
    fig.savefig(out, dpi=100); plt.close(fig)


def fig_torque(d, out):
    fig, axs = plt.subplots(1, 2, figsize=(16, 6.5))
    runs = [("extended_45", "Extended, 45 mm board"), ("ext100_57", "stock +100/link, 57 mm"), ("ext125_57", "stock +125/link, 57 mm")]
    ax = axs[0]; w = 0.26
    for k, (f, nm) in enumerate(runs):
        R = load(d, f"torques_{f}.json")
        if not R:
            continue
        J = R["speeds"]["2.0"]["joints"]
        for ji, j in enumerate(("shoulder_lift", "elbow_flex", "wrist_flex")):
            ax.bar(ji + (k - 1) * w, J[j]["peak"], w * 0.45, color=["#4c72b0", "#8172b3", "#c44e52"][k], label=nm + " peak" if ji == 0 else None)
            ax.bar(ji + (k - 1) * w + w * 0.47, J[j]["rms"], w * 0.45, color=["#4c72b0", "#8172b3", "#c44e52"][k], alpha=0.45, label=nm + " RMS" if ji == 0 else None)
            ax.text(ji + (k - 1) * w, J[j]["peak"] + 0.04, f"{J[j]['peak']:.2f}", ha="center", fontsize=7)
    ax.axhline(STALL12, color="purple", ls="--"); ax.text(2.45, STALL12 + 0.04, "12 V stall 2.94 N.m", color="purple", ha="right", fontsize=8)
    ax.axhline(STALL74, color="r", ls="--"); ax.text(2.45, STALL74 + 0.04, "7.4 V stall 1.91", color="r", ha="right", fontsize=8)
    ax.axhline(STALL12 / 2, color="purple", ls=":"); ax.text(2.45, STALL12 / 2 + 0.04, "50% of 12 V stall", color="purple", ha="right", fontsize=8)
    ax.set_xticks(range(3)); ax.set_xticklabels(["shoulder_lift", "elbow_flex", "wrist_flex"]); ax.set_ylabel("N.m (incl. 10% friction margin)")
    ax.set_title("Pick-and-place torques: gravity + 60 g king + accelerations (peak joint speed 2 rad/s)"); ax.legend(fontsize=7, loc="upper right"); ax.set_ylim(0, 3.4)
    ax = axs[1]
    for f, nm, col in (("extended_45", "Extended 45 mm", "#4c72b0"), ("ext125_57", "stock +125/link 57 mm", "#c44e52")):
        R = load(d, f"torques_{f}.json")
        if R and R["speeds"]["2.0"]["series"]:
            s = np.array(R["speeds"]["2.0"]["series"]["shoulder_lift"]); ax.plot(np.arange(len(s)) * 0.05, s, color=col, label=nm + " shoulder_lift")
            s = np.array(R["speeds"]["2.0"]["series"]["elbow_flex"]); ax.plot(np.arange(len(s)) * 0.05, s, "--", color=col, label=nm + " elbow_flex")
    ax.axhline(STALL12, color="purple", ls="--"); ax.axhline(STALL74, color="r", ls="--")
    ax.set_xlabel("time along one pick-and-place, s"); ax.set_ylabel("N.m"); ax.legend(fontsize=8); ax.grid(True, lw=0.3); ax.set_title("Torque along a far-corner pick and place")
    fig.savefig(out, dpi=100); plt.close(fig)


def fea_panel(ax, d, which, ext, mat, case, vmax):
    p = Path(d) / "fea" / f"field_{which}_{ext}_{mat}_{case}.npz"
    if not p.exists():
        ax.axis("off"); return None
    z = np.load(p); cen, vm, U = z["cen"], z["vm"], z["U"]
    h = 4.0
    xb = np.floor((cen[0] - cen[0].min()) / h).astype(int); yb = np.floor((cen[1] - cen[1].min()) / h).astype(int)
    G = np.full((yb.max() + 1, xb.max() + 1), np.nan)
    for i in np.argsort(vm):
        G[yb[i], xb[i]] = vm[i]
    im = ax.imshow(G, origin="lower", cmap="inferno", vmin=0, vmax=vmax, extent=[cen[0].min(), cen[0].max() + h, cen[1].min(), cen[1].max() + h], interpolation="nearest", aspect="equal")
    ax.set_title(f"{which} plate +{ext} mm, PLA, {'operating' if case == 'op' else 'servo stall 2.94 N.m'}: max vM {vm.max():.1f} MPa, max displacement {np.abs(U).max():.2f} mm", fontsize=8)
    ax.set_yticks([])
    return im


def fig_fea(d, out):
    F = load(d, "fea/fea.json")
    fig, axs = plt.subplots(4, 2, figsize=(15, 8.5))
    vm_all = []
    for w in ("upper", "fore"):
        for e in (125, 0):
            for cs in ("op", "stall"):
                p = Path(d) / "fea" / f"field_{w}_{e}_PLA_{cs}.npz"
                if p.exists():
                    vm_all.append(np.percentile(np.load(p)["vm"], 99.7))
    vmax = max(vm_all) if vm_all else 5
    im = None
    for c, ee in enumerate((125, 0)):
        for r, (w, cs) in enumerate((("upper", "op"), ("upper", "stall"), ("fore", "op"), ("fore", "stall"))):
            s = fea_panel(axs[r, c], d, w, ee, "PLA", cs, vmax)
            im = s or im
    if im is not None:
        fig.colorbar(im, ax=axs, shrink=0.7, label="von Mises, MPa (max through the thickness; PLA yield ~45 MPa in layer, 25 across layers)")
    fig.suptitle("FEA of the stretched stock plates (voxel hex model, 4 mm, 70% stiffness knock-down): left +125 mm, right stock. Stresses are far below yield; the weak spots are the screw bosses, not the plate", fontsize=10)
    fig.savefig(out, dpi=95); plt.close(fig)
    # table
    fig, ax = plt.subplots(figsize=(18, 7)); rows = [["plate", "ext", "material", "case", "peak vM away from supports", "SF vs yield (XY)", "SF vs layer strength (Z)", "tip displacement x/y/z, mm"]]
    for r in (F or []):
        for case in ("op", "stall"):
            c = r[case]; t = c["tip_defl_xyz_mm"]
            rows.append([r["which"], f"+{int(r['ext_mm'])}", r["mat"], "operating (3 g, peak torque)" if case == "op" else "servo stall 2.94 N.m",
                         f"{c['vm_peak_away']:.2f} MPa", f"{c['sf_yield_xy']:.0f}", f"{c['sf_layer_z']:.0f}", "-" if t is None else f"{t[0]:.2f} / {t[1]:.2f} / {t[2]:.2f}"])
    table(ax, rows, [0.07, 0.06, 0.08, 0.22, 0.17, 0.1, 0.13, 0.17], [10, 8, 8, 30, 24, 12, 20, 24], fs=8, scale=1.5)
    fig.savefig(Path(out).with_name("fig_fea_table.png"), dpi=100, bbox_inches="tight"); plt.close(fig)


def fig_fea_cand(d, out):
    rows = [["design", "plate", "weakest span section (area / I about the joint axis)", "operating (3 g + peak torque): peak vM / SF vs yield", "operating: plate tip displacement", "servo stall 2.94 N.m: peak vM / SF"]]
    F = load(d, "fea_cand/fea_cand.json") or []
    for r in sorted(F, key=lambda r: (r["which"] != "upper", "_stock" in r["stl"])):
        ws = r["weakest_section"]; o = r["op"]; s = r["stall"]
        nm = "stock section stretched (+125)" if "_stock" in r["stl"] else "thin two-rail span (+125, print-kit first candidate)"
        rows.append([nm, f"{r['which']} {r['length_mm']:.0f} mm, PLA", f"{ws['area_mm2']:.0f} mm2 / {ws['I_mm4']/1000:.0f}k mm4", f"{o['vm_peak_away']:.1f} MPa / SF {o['sf_yield_xy']:.0f}", f"{o['tip_defl_z_mm']:.2f} mm", f"{s['vm_peak_away']:.1f} MPa / SF {s['sf_yield_xy']:.0f}"])
    fig, ax = plt.subplots(figsize=(18, 4.5))
    table(ax, rows, [0.24, 0.12, 0.17, 0.19, 0.13, 0.15], [40, 22, 28, 32, 22, 24], fs=9, scale=2.1)
    ax.set_title("FEA of the print kit's +125 mm link candidates (voxel 4 mm, PLA x0.7 stiffness). PETG: same stress, deflection x1.6. Thin-rail deflection is mesh-sensitive: 2.0 mm at 4 mm voxels, 3.2 mm at 3 mm (upper arm)", fontsize=9)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def fig_stability(d, out):
    S = load(d, "stability.json")
    fig, axs = plt.subplots(1, 3, figsize=(18, 6))
    arms = ["stock", "extended", "ext100", "ext125"]; nm = ["stock", "Extended", "stock+100", "stock+125"]
    ax = axs[0]
    ax.bar(np.arange(4) - 0.2, [S["follower"][a]["weight_moment_Nm"] for a in arms], 0.4, label="static (arm + 60 g king)")
    ax.bar(np.arange(4) + 0.2, [S["follower"][a]["dynamic_moment_Nm"] for a in arms], 0.4, label="dynamic (x2.5)")
    ax.plot(range(4), [S["follower"][a]["fault_moment_Nm"] for a in arms], "ro--", label="servo-stall fault (2.94 + static)")
    ax.set_xticks(range(4)); ax.set_xticklabels(nm); ax.set_ylabel("N.m about the pan axis"); ax.legend(fontsize=8); ax.set_title("Overturning moment at the farthest pose")
    ax = axs[1]
    ax.bar(np.arange(4) - 0.2, [S["follower"][a]["clamp_force_dynamic_N_total"] for a in arms], 0.4, label="SF 2 on dynamic moment")
    ax.bar(np.arange(4) + 0.2, [S["follower"][a]["clamp_force_fault_N_total"] for a in arms], 0.4, label="SF 1.5 on stall fault")
    ax.set_xticks(range(4)); ax.set_xticklabels(nm); ax.set_ylabel("N total at the rear edge (0.7 kg, 250 x 250 mm plate)"); ax.legend(fontsize=8); ax.set_title("Hold-down force needed")
    ax = axs[2]; ax.axis("off")
    ax.text(0, 1, "Base design (all arms)\n\n"
            "- 250 x 250 x 12 mm plywood or 6 mm aluminium plate (0.7 kg), pan axis at the centre.\n"
            "- Two bolts or clamps at the REAR edge: >= 60 N each (hand-tight F-clamp ~100-300 N).\n"
            "  Without them every arm tips at full reach under 2.5x dynamic load.\n"
            "- Do not rely on friction for the pan: the pan servo can apply 2.94 N.m (yaw);\n"
            "  two clamps 120 mm from the axis at mu 0.4 and 60 N hold only ~5.8 N.m: bolt\n"
            "  the plate to the table or to the board plywood (4 x M4).\n"
            "- Rubber feet do not stop walking: bolt it.\n"
            "- A 135+ mm riser or boom adds ~0.1 m of lever: re-check (tipping moment x1.4).", va="top", fontsize=10)
    fig.savefig(out, dpi=100); plt.close(fig)


def fig_collide(d, out):
    cmap = ListedColormap(["#2ca02c", "#98df8a", "#ffdd57", "#ff9f40", "#d62728", "#7f7f7f"]); norm = BoundaryNorm([-1.5, 5, 17, 35, 47, 75, 100], cmap.N)
    fig, axs = plt.subplots(1, 2, figsize=(14, 6.8)); R = load(d, "collide_ext125_57.json")
    for ax, scen in zip(axs, ("start", "crowd")):
        m = np.array(R[scen]["min_tilt"], float)
        img = np.where(m < 0, 90, np.abs(m))
        for f in range(8):
            for r in range(8):
                ax.add_patch(Rectangle((f, r), 1, 1, color=cmap(norm(img[r, f])), ec="k", lw=0.5))
                ax.text(f + 0.5, r + 0.5, "x" if m[r, f] < 0 else f"{int(m[r, f])}", ha="center", va="center", fontsize=8)
        ax.set_xlim(0, 8); ax.set_ylim(0, 8); ax.set_aspect("equal")
        ax.set_title(f"stock +125/link, 57 mm: {'initial position' if scen == 'start' else 'all 64 squares occupied (random mix)'}\n{R[scen]['free_fraction']*100:.0f}% of squares reachable with no hand/arm contact with a neighbouring piece (tilt <= 45 deg)", fontsize=9)
    fig.suptitle("MuJoCo collision check: number = smallest tilt (deg, sign dropped) with a collision-free pose; x = none found")
    fig.savefig(out, dpi=100); plt.close(fig)


def fig_leader(d, out):
    S = load(d, "stability.json")
    rows = [["option", "leader parts", "print time / filament", "extra servos / cables", "leader droop (unpowered, worst pose)", "software / config"],
            ["Extended (today's plan)", "2 plates 192 + 181 mm (same STL as the follower)", "5 h 31 m, 155 g (X1C)", "longer cables (+~100 mm), 12 V shoulder not needed on the leader", f"shoulder {S['leader']['extended']['horizontal_stretch']['shoulder_lift']:.2f} N.m (stock leader {S['leader']['stock']['horizontal_stretch']['shoulder_lift']:.2f}): rubber band or hold current", "none"],
            ["a: stock +125/link", "2 plates 267 + 256 mm", "~8-9 h, ~220 g (diagonal on a 256 mm bed; or split-and-bolt)", "cables +200 mm", f"shoulder {S['leader']['ext125']['horizontal_stretch']['shoulder_lift']:.2f} N.m, elbow {S['leader']['ext125']['horizontal_stretch']['elbow_flex']:.2f}: spring on the shoulder needed; use the freed 1/345 servos on shoulder + elbow", "update the two lengths in the leader-follower mapping only if you use Cartesian teleop; joint mapping is unchanged"],
            ["b: rail", "none (rail positioned by IK from the leader's end-effector, or a foot pedal / two buttons for +- travel)", "0", "a button or pedal on the USB bus (~$5)", "unchanged", "rail axis in the teleop loop: policy sees no rail; scripted rail positioning per move"],
            ["c: extra joint", "1 link (~50-100 mm) + 1 joint housing", "~2 h, 50 g", "+1 STS3215 (used as an encoder; 1/147 or 1/345) + cable", "+8% shoulder", "7-joint leader/follower config, new calibration, pattern: rabhishek100 so101e plugin (elbow_rotate -> extra_flex)"],
            ["f: two stations / 2 arms", "none (one leader, software switch)", "0", "none", "unchanged", "switch which follower mirrors the leader; hand-off logic only for scripted play"]]
    fig, ax = plt.subplots(figsize=(19, 7))
    table(ax, rows, [0.12, 0.16, 0.14, 0.16, 0.2, 0.22], [18, 28, 24, 28, 34, 36], fs=8, scale=3.0, hl=[2])
    ax.set_title("Leader counterpart of each option (teleop must stay joint-for-joint)", fontsize=11)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def fig_recommend(d, out):
    rows = [["", "A. FINAL: longer links, stock +125 per link", "B. overhead boom rail (Extended arm)", "C. two Extended arms / stations", "D. fallback: today's Extended"],
            ["57 mm all-green", "YES: all 64 squares at <= 15 deg (59 mm limit)", "YES, with a 120-130 mm rail over the board", "YES (vertical)", "NO: 40 mm all-green, 44/64 at 57 mm"],
            ["axes the VLA sees", "6 joints (unchanged)", "6 joints + rail", "2 x 6 joints", "6 joints"],
            ["new parts (follower + leader)", "4 plates 267/256 mm (+8 h, 232 g per arm in the stock section), shoulder springs, 2 x 12 V servos per arm", "rail + boom + carriage + motor, 135-150 mm riser; leader unchanged", "second follower (6 servos) + mount; leader unchanged", "2 plates per arm (planned)"],
            ["12 V shoulder torque (stall 2.94)", "2.57 peak / 2.03 RMS: SF 1.14, needs a spring (50%: SF 1.8)", "1.83 / 1.36: SF 1.6", "1.83 / 1.36: SF 1.6", "1.83 / 1.36: SF 1.6"],
            ["biggest risk", "torque and thermal margin, droop of 260 mm links (stock-section links 3x stiffer than thin rails)", "overhead structure over the board, tipping, calibration of a 7th axis, a human reaches under it", "2 arms to calibrate, hand-off, pi0.5 is single-arm", "board too small for the user's goal"],
            ["verdict", "pick this: one arm, joint space unchanged; build the spring first, test-print ONE link, measure sag", "best if the shoulder cannot be made to hold: keeps today's torques", "best for scripted (IK) play only", "use for a 40 mm board until A is built"]]
    fig, ax = plt.subplots(figsize=(19, 8.5))
    table(ax, rows, [0.13, 0.25, 0.22, 0.2, 0.2], [18, 44, 40, 34, 34], fs=9, scale=3.3, hl=[6])
    ax.set_title("Recommendation: stock +125 mm per link (follower AND leader), shoulder springs, 12 V servos", fontsize=12)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--res", default="results/arm_57mm"); a = ap.parse_args()
    d = Path(a.res)
    for fn, name in ((fig_overview, "fig_overview.png"), (fig_frontier, "fig_frontier.png"), (fig_options_table, "fig_options_table.png"), (fig_rz, "fig_reach_rz.png"), (fig_rails, "fig_rails.png"),
                     (fig_torque, "fig_torque.png"), (fig_fea, "fig_fea.png"), (fig_fea_cand, "fig_fea_cand.png"), (fig_stability, "fig_stability.png"), (fig_collide, "fig_collide.png"),
                     (fig_leader, "fig_leader.png"), (fig_recommend, "fig_recommend.png")):
        try:
            fn(d, d / name); print("ok", name, flush=True)
        except Exception as e:  # keep going so one missing input does not block the others
            print("FAILED", name, repr(e), flush=True)


if __name__ == "__main__":
    main()
