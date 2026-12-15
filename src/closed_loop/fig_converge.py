"""How far the closed loop gets: the TRUE horizontal offset between the grasp point (physics runs; the TCP in older runs) and the
piece at every stage of the pick, every episode.

  python fig_converge.py NOMINAL_RUN STRESS_RUN OUT.png [--title "..."]

Truth from the simulation: the logged true camera pose of each look times the true camera-to-TCP transform (the true hand-eye),
against the piece's true position. Stages: the first hover look (before any correction = what forward kinematics alone gives),
the second hover look (after one correction), the 65 and 45 mm levels, the pre-grasp height, the grasp height right after the
blind plunge, and the grasp error at closing (after the final correction at the grasp height). One line per episode, the median
bold; the open loop's error at closing (same episodes, no camera) on the left for reference.
Physics runs (sim_pick.py --physics 1): every look logs the true offset itself (true_uv_mm: the piece from the grasp point, from the
contact world), the closing stage is the FIRST close, and the line's colour is what really happened (green: held at the first close,
amber: held after a retry, red: not held).
"""
import argparse
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from arm_long import LongArm  # noqa: E402
from perceive import inv  # noqa: E402

STAGES = [("hover0", "1st look\n(FK only)"), ("hover1", "after 1\ncorrection"), ("d65_0", "65 mm"), ("d45_0", "45 mm"),
          ("pre0", "pre-grasp"), ("final0", "after the\nplunge"), ("closing", "jaw\ncloses")]
INK, INK2, GRID, LOOP, OPEN = "#191919", "#666666", "#e6e6e6", "#00b894", "#257de0"
RETRY, FAIL = "#e8a33d", "#ec4647"


def p_tcp_cam(run):
    a = json.load(open(os.path.join(run, "args.json")))
    he = a["hand_eye"] if os.path.exists(a["hand_eye"]) else os.path.join(os.path.expanduser("~/chess180"), a["hand_eye"])
    arm = LongArm(hand_eye=he)
    return (inv(arm.T_gc) @ arm.T_g_tcp)[:, 3]


def curves(run):
    p = p_tcp_cam(run)
    rows = [json.loads(l) for l in open(os.path.join(run, "episodes.jsonl")) if l.strip()]
    out, opens = [], []
    for r in rows:
        g = r["grasp"]
        phys = "lift_mm" in g
        if r["cond"] == "open":
            opens.append((g.get("first") or g)["xy_mm"])
        if r["cond"] != "loop":
            continue
        if phys:
            c = {s: np.nan for s, _ in STAGES}
            for x in r["log"]:
                if x["tag"] in c and "true_uv_mm" in x and np.isnan(c[x["tag"]]):
                    c[x["tag"]] = float(np.hypot(*x["true_uv_mm"]))
            c["closing"] = (g.get("first") or g)["xy_mm"]
            c["ok"] = g["ok"]
            c["col"] = (LOOP if g.get("tries", 1) == 1 else RETRY) if g["ok"] else FAIL
            out.append(c)
            continue
        truth = None
        for x in r["log"]:
            k = "piece_err_mm_rot" if "piece_err_mm_rot" in x else ("piece_err_mm_raw" if "piece_err_mm_raw" in x else None)
            if k and x.get("piece_xy_meas") is not None:
                truth = np.array(x["piece_xy_meas"]) - np.array(x[k]) / 1000
                break
        if truth is None:                       # no piece read at all: the grasp truth still holds the final number
            out.append({s: np.nan for s, _ in STAGES} | {"closing": r["grasp"]["xy_mm"], "ok": r["grasp"]["ok"],
                                                          "col": LOOP if r["grasp"]["ok"] else FAIL})
            continue
        c = {s: np.nan for s, _ in STAGES}
        for x in r["log"]:
            if x["tag"] in c and "T_cam_true" in x and np.isnan(c[x["tag"]]):
                t = (np.array(x["T_cam_true"]) @ p)[:2]
                c[x["tag"]] = float(np.linalg.norm(t - truth) * 1000)
        c["closing"] = r["grasp"]["xy_mm"]
        c["ok"] = r["grasp"]["ok"]
        c["col"] = LOOP if c["ok"] else FAIL
        out.append(c)
    return out, np.array(opens, float)


def panel(ax, C, opens, title, phys=False):
    xs = np.arange(len(STAGES))
    M = np.array([[c[s] for s, _ in STAGES] for c in C], float)
    for c, m in zip(C, M):
        ok = np.isfinite(m)
        col = c["col"]
        strong = col != LOOP
        ax.plot(xs[ok], m[ok], color=col, alpha=0.85 if strong else 0.35, lw=1.4 if strong else 1.2, zorder=3 if strong else 2)
        ax.scatter([xs[-1]], [m[-1]], s=18, color=col, alpha=0.9 if strong else 0.6, zorder=3, edgecolor="none")
    med = np.nanmedian(M, axis=0)
    ax.plot(xs, med, color=INK, lw=2.6, zorder=4, marker="o", ms=5)
    for x, m in zip(xs, med):
        ax.text(x, m + 0.25, f"{m:.1f}", ha="center", va="bottom", fontsize=9.5, color=INK, zorder=5)
    rng = np.random.default_rng(0)
    ax.scatter(-1 + rng.uniform(-0.15, 0.15, len(opens)), opens, s=22, color=OPEN, edgecolor="white", lw=0.8, zorder=3)
    if len(opens):
        mo = float(np.median(opens))
        ax.plot([-1.25, -0.75], [mo, mo], color=INK, lw=2, zorder=4)
        ax.text(-1, mo + 0.25, f"{mo:.1f}", ha="center", va="bottom", fontsize=9.5, color=INK)
    if not phys:
        ax.axhline(2.0, color=INK2, lw=1, ls=(0, (4, 3)), zorder=1)
        ax.text(len(STAGES) - 0.55, 2.0, "board grasp tolerance", ha="right", va="bottom", fontsize=8.5, color=INK2)
    ax.axvline(-0.5, color=GRID, lw=1)
    ax.set_xticks(np.r_[-1, xs], ["open loop\n(no camera)"] + [n for _, n in STAGES], fontsize=9, color=INK)
    ax.set_xlim(-1.5, len(STAGES) - 0.5)
    top = np.nanpercentile(np.r_[M[np.isfinite(M)], opens], 98) if np.isfinite(M).any() else 10
    ax.set_ylim(0, max(6.0, top * 1.1))
    ax.set_ylabel(f"true {'grasp point' if phys else 'TCP'} to piece offset (mm)", fontsize=10, color=INK)
    n_ok = sum(c["ok"] for c in C)
    ax.set_title(f"{title}: {len(C)} picks, {n_ok} {'held' if phys else 'grasped'}", fontsize=12, color=INK, loc="left")
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, length=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("nominal")
    ap.add_argument("stress")
    ap.add_argument("out")
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    fig, axs = plt.subplots(1, 2, figsize=(15, 5.6), dpi=160)
    phys = False
    for ax, run, t in ((axs[0], a.nominal, "Nominal arm errors"), (axs[1], a.stress, "Stress: 2x joint, 3x hand-eye error")):
        rows = [json.loads(l) for l in open(os.path.join(run, "episodes.jsonl")) if l.strip()]
        phys = all("lift_mm" in r["grasp"] for r in rows)
        C, opens = curves(run)
        panel(ax, C, opens, t, phys)
    if a.title:
        fig.suptitle(a.title, x=0.05, ha="left", fontsize=14, color=INK)
    if phys:
        note = ("Jaw, pieces and neighbours in a MuJoCo contact world; outcome = the piece really lifted. Thin lines: one pick each "
                "(green: held at the first close, amber: held after a retry, red: not held). Bold: median. Values above the 98th percentile are cut off.")
    else:
        note = ("The jaw closing itself is NOT simulated: success is a geometric rule on this offset (pad strike / pad miss). "
                "Thin lines: one pick each (red: rule says fail); a pick where no look found the board has its last point only. "
                "Bold: median of the picks with a value. Values above the 98th percentile are cut off.")
    fig.text(0.05, 0.005, note, fontsize=8.5, color=INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 0.95 if a.title else 1))
    fig.savefig(a.out, facecolor="white")
    print(a.out)


if __name__ == "__main__":
    main()
