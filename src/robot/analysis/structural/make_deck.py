"""Builds the feh deck results/structural/feh/ (ordered PNGs + captions/<name>.txt) from the figures and JSONs."""
from __future__ import annotations

import json
import shutil
import textwrap
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from common import RESULTS, SCRATCH

FIG = RESULTS / "figs"; FEH = RESULTS / "feh"; CAP = FEH / "captions"
GREEN, AMBER, RED = "#d4edda", "#fff3cd", "#f8d7da"


def table_fig(rows, header, colw, out, title, subtitle="", fs=13, figsize=(17, 9.5)):
    """Manual table: fixed column widths (characters), wrapped text, row height from the line count, last element of each row = colour key."""
    fig = plt.figure(figsize=figsize); ax = fig.add_axes([0.01, 0.01, 0.98, 0.98]); ax.axis("off"); ax.set_xlim(0, 1); ax.set_ylim(0, 1)
    ax.text(0.0, 0.985, title, fontsize=19, fontweight="bold", va="top")
    if subtitle:
        ax.text(0.0, 0.945, subtitle, fontsize=11, color="#555", va="top")
    tot = float(sum(colw)); xs = np.concatenate([[0], np.cumsum(colw) / tot])
    lh = 0.0285 * fs / 12.0; y = 0.90
    def row(cells, fills, bold=False):
        nonlocal y
        wr = [textwrap.fill(str(c), int(w * 1.0 * 12.0 / fs * 1.45)) for c, w in zip(cells, colw)]; n = max(c.count("\n") + 1 for c in wr); h = lh * n + 0.012
        for k, (c, f) in enumerate(zip(wr, fills)):
            ax.add_patch(plt.Rectangle((xs[k], y - h), xs[k + 1] - xs[k], h, fc=f, ec="#bbb", lw=0.8))
            ax.text(xs[k] + 0.004, y - 0.006, c, fontsize=fs, va="top", fontweight="bold" if bold else "normal", linespacing=1.15)
        y -= h
    row(header, ["#e8ecf1"] * len(header), bold=True)
    for r in rows:
        fills = ["white"] * (len(header) - 1) + [{"g": GREEN, "a": AMBER, "r": RED}[r[-1]]]
        row(r[:-1], fills)
    fig.savefig(out, dpi=100); plt.close(fig)


def overview():
    rows = [
        ["Forearm plate (follower)", "operating + servo stall, 5 TCP directions", "in-plane SF >= 9.0, layer SF >= 3.6 (target 2-3)", "PASS", "g"],
        ["Upper-arm plate, spring ear v1", "far reach + spring (sustained)", "rails 1.2 MPa; ear root layer SF 2.2 (target 3)", "FAIL: ear root", "r"],
        ["Upper-arm plate, gusseted ear (6 perimeters)", "far reach + spring, servo stall", "11 cases at 1.8 mm: ear root layer SF 9.7 sustained, 7.3-8.2 stall; all layer SF >= 3.0; target 3 / 2", "PASS", "g"],
        ["Shoulder bracket + spring post", "stall, far reach, spring 31 N max", "in-plane SF >= 5.8, layer >= 3.9", "PASS (spring < 45 N)", "g"],
        ["Horn holes (yoke), layer adhesion", "servo stall 2.94 N.m", "layer SF 1.8 (tets) - 3.3 (bricks); operating 4.5", "MARGINAL at stall", "a"],
        ["Leader forearm: flat / standing elbow-end piece", "20 N hand force at the handle, far pose", "layer SF 1.1 -> 2.8 (target 2); 30 N gives 1.6-1.9", "PASS at 20 N standing", "g"],
        ["Leader upper-arm yoke: flat / standing piece B", "20 N hand force, far pose", "layer SF 0.63 -> 1.4 (allowable 6 -> 10-14 N); 10 N cap gives >= 2.8", "FAIL at 20 N, PASS at 10 N", "a"],
        ["Splice, bearing version (3 mm dowels)", "stall", "dowel bearing SF >= 14.7, pin shear 55, 0.17 mm at the TCP; (friction version: slip SF 1.1-1.3)", "PASS if reamed to zero slop", "g"],
        ["Servo torque", "far corner, with / without spring", "1.33 / 2.41 N.m of 2.94", "PASS only with spring", "a"],
        ["Base: plate free / 2 rear clamps", "static, stall, hand pull", "SF 0.0-0.4; clamps need 600-800 N", "FAIL", "r"],
        ["Base: plate + 4 corner hold-downs", "stall, collision, 30 N hand, leader yank", "<= 150 N (yank 269 N): #8 screws 250 N, M4 inserts / T-nuts 600 N", "PASS with M4 inserts", "g"],
        ["TCP error budget (backlash +-0.5 deg)", "128 grasp/carry poses", "13 mm worst case, 7 mm RSS, sag 3.3 mm", "FAIL on paper, measure", "r"],
        ["Creep / fatigue", "sustained and cyclic stress", "plates 1.2-1.8 MPa vs 15.7 MPa allowable", "PASS", "g"],
    ]
    table_fig(rows, ["part", "load case", "result", "verdict"], [26, 27, 44, 24], FIG / "overview.png",
              "Long arm +140/+150: links will not break, the planned base will tip", "Targets: SF >= 3 sustained, >= 2 transient, 1.5 base fault. CalculiX + scikit-fem, PLA with FDM shell/infill, 50% layer knock-down.")


def convergence():
    pitch = np.array([2.4, 1.8, 1.5]); rails = [2.03, 2.28, 2.29]; yoke = [2.94, 2.62, 3.32]; rot = [12.98, 14.85, 16.13]
    fig, axs = plt.subplots(1, 3, figsize=(16, 4.8), constrained_layout=True)
    for ax, y, t, hand in zip(axs, (rails, yoke, rot), ("rail max principal stress (MPa)", "yoke (horn end) hot spot (MPa)", "distal rotation (mrad)"), (3.08, None, 14.48)):
        ax.plot(pitch, y, "o-", c="#1b9e77"); ax.invert_xaxis(); ax.set_xlabel("brick size (mm)"); ax.set_title(t, fontsize=11)
        if hand:
            ax.axhline(hand, ls="--", c="#d95f02"); ax.text(pitch[0], hand, " hand beam", va="bottom", c="#d95f02")
    fig.suptitle("Mesh convergence, forearm, servo stall with the TCP pushed in (3 voxel sizes)", fontsize=13)
    fig.savefig(FIG / "convergence.png", dpi=75); plt.close(fig)


def text_slide(title, lines, out, fs=13, figsize=(17, 9.5)):
    fig, ax = plt.subplots(figsize=figsize); ax.axis("off")
    ax.text(0.0, 1.0, title, fontsize=18, fontweight="bold", transform=ax.transAxes, va="top")
    y = 0.92
    for ln in lines:
        wrapped = textwrap.fill(ln, 118); n = wrapped.count("\n") + 1
        ax.text(0.0, y, wrapped, fontsize=fs, transform=ax.transAxes, va="top"); y -= 0.045 * n + 0.02
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def bracket_fig():
    d = json.load(open(RESULTS / "fe/bracket_e140_150_v2.json"))["cases"]
    names = [n for n in d if "design" not in n]; regs = ["spring_post_and_strut", "pan_flange", "body_and_servo_pocket"]
    fig, axs = plt.subplots(1, 2, figsize=(17, 6), constrained_layout=True)
    for ax, key, ttl in zip(axs, ("sf_inplane_p1", "sf_layer"), ("in-plane safety factor (45 MPa / max principal)", "layer-adhesion safety factor (50% knock-down)")):
        x = np.arange(len(names)); w = 0.27
        for k, r in enumerate(regs):
            v = [min(d[n]["regions"][r][key], 60) for n in names]; ax.bar(x + (k - 1) * w, v, w, label=r)
        ax.axhline(2, color="r", ls="--"); ax.axhline(3, color="orange", ls="--"); ax.set_xticks(x); ax.set_xticklabels(names, rotation=70, ha="right", fontsize=8); ax.set_title(ttl); ax.set_yscale("log")
    axs[0].legend(fontsize=8)
    dd = json.load(open(RESULTS / "fe/bracket_e140_150_v2.json"))["cases"]["spring_design_100N"]["regions"]
    fig.suptitle("Shoulder bracket with the printed spring post (CalculiX, 2 mm bricks). Red/orange: targets 2 and 3. At the 100 N design load: flange layer SF %.1f, body in-plane %.1f" % (dd["pan_flange"]["sf_layer"], dd["body_and_servo_pocket"]["sf_inplane_p1"]), fontsize=12)
    fig.savefig(FIG / "bracket.png", dpi=70); plt.close(fig)


def gusset_fig():
    a = json.load(open(RESULTS / "fe/upper_e140_150_v24_PLA.json"))["cases"]; b = json.load(open(RESULTS / "fe/upper_e140_150_g24_PLA.json"))["cases"]
    c = json.load(open(RESULTS / "fe/upper_e140_150_v15_PLA.json"))["cases"]
    names = [n for n in b if n in a]
    fig, ax = plt.subplots(figsize=(15, 5.8), constrained_layout=True); x = np.arange(len(names)); w = 0.27
    ax.bar(x - w, [a[n]["regions"]["rails"]["sf_layer"] for n in names], w, label="ear v1, 2.4 mm bricks")
    ax.bar(x, [b[n]["regions"]["rails"]["sf_layer"] for n in names], w, label="gusseted ear, 2.4 mm bricks")
    ax.bar(x + w, [c[n]["regions"]["rails"]["sf_layer"] if n in c else 0 for n in names], w, label="ear v1, 1.5 mm bricks (finer: root singularity)")
    ax.axhline(3, color="orange", ls="--", label="target sustained 3"); ax.axhline(2, color="r", ls="--", label="target transient 2")
    ax.set_xticks(x); ax.set_xticklabels(names, rotation=30, ha="right"); ax.set_ylabel("layer-adhesion SF at the ear root"); ax.legend(fontsize=9)
    ax.set_title("Spring ear root, upper arm: the print kit's root gusset raises the layer SF 1.5-1.7x at equal mesh; the sharp v1 corner loses SF as the mesh is refined", fontsize=11)
    fig.savefig(FIG / "ear_gusset.png", dpi=70); plt.close(fig)


def handfe_fig():
    hand = json.load(open(RESULTS / "handcalc_ext140_150.json")); fo = json.load(open(RESULTS / "fe/fore_e140_150_v15_PLA.json"))["cases"]; up = json.load(open(RESULTS / "fe/upper_e140_150_v15_PLA.json"))["cases"]
    xs, ys, lab = [], [], []
    for link, fe_ in (("fore", fo), ("upper", up)):
        for n, c in fe_.items():
            k = f"{link}/{n}"
            if k in hand:
                xs.append(hand[k]["sigma_max"]); ys.append(c["regions"]["rails"]["p1_p999"] if link == "fore" else c["regions"]["rails"]["p1_p999"]); lab.append(link)
    fig, ax = plt.subplots(figsize=(7.5, 7), constrained_layout=True)
    for l, col in (("fore", "#1b9e77"), ("upper", "#7570b3")):
        ax.scatter([x for x, q in zip(xs, lab) if q == l], [y for y, q in zip(ys, lab) if q == l], c=col, label=l)
    m = max(xs + ys) * 1.1; ax.plot([0, m], [0, m], "k--", lw=.8); ax.plot([0, m], [0, 1.3 * m], "k:", lw=.6); ax.plot([0, m], [0, 0.7 * m], "k:", lw=.6)
    ax.set_xlabel("hand beam (shell + infill sections), MPa"); ax.set_ylabel("FE rails 99.9th percentile max principal, MPa"); ax.legend(); ax.set_title("Hand beams vs CalculiX, all load cases (dotted: +-30%)", fontsize=11)
    fig.savefig(FIG / "hand_vs_fe.png", dpi=75); plt.close(fig)


def splice_fig():
    d = json.load(open(RESULTS / "splice_ext140_150.json"))
    fig, axs = plt.subplots(1, 2, figsize=(16, 5.5), constrained_layout=True)
    for ax, link in zip(axs, ("upper", "fore")):
        ks = [k for k in d if k.startswith(link + "/") and "plate_force_N" in d[k]]; names = [k.split("/")[1] for k in ks]; x = np.arange(len(ks)); w = 0.4
        ax.bar(x - w / 2, [d[k]["SF_slip"] for k in ks], w, label="slip SF as tightened"); ax.bar(x + w / 2, [d[k]["SF_slip_after_creep"] for k in ks], w, label="slip SF after 50% preload loss")
        ax.axhline(1.5, color="r", ls="--", label="target 1.5"); ax.set_xticks(x); ax.set_xticklabels(names, rotation=70, ha="right", fontsize=8); ax.set_title(f"{link} splice: friction-grip safety factor (4 x M3, 0.25 N.m, mu 0.25)")
        ax.set_yscale("log"); ax.legend(fontsize=8)
    fig.suptitle("Two-piece link splice (print-kit-split): bolts/plates/tenon have SF >= 14; the joint is slip-critical, a slip would rotate it 20 mrad (9 mm at the TCP)", fontsize=12)
    fig.savefig(FIG / "splice.png", dpi=70); plt.close(fig)


def build():
    FEH.mkdir(parents=True, exist_ok=True); CAP.mkdir(exist_ok=True)
    overview(); convergence(); bracket_fig(); gusset_fig(); handfe_fig(); splice_fig()
    text_slide("Credibility checks", [
        "Mesh convergence (forearm, 3 brick sizes): rail stress 2.03 / 2.28 / 2.29 MPa (converged to 0.4%), yoke hot spot +-12% (staircase), distal rotation 13.0 / 14.9 / 16.1 mrad against 14.5 mrad from the hand beam.",
        "Hand beams vs FE rails (22 cases): median difference 10%, 82% within 30%, range -41% to +87% (scatter slide); SFs come from the FE.",
        "CalculiX vs scikit-fem (same mesh, loads, orthotropic per-element material): max displacement 0.763098 vs 0.763098 mm (7e-7); 99.9th percentile von Mises 6.86 vs 7.59 MPa (+11%, scikit-fem samples more quadrature points).",
        "Load sets: equilibrium residual < 0.1 N in every run, support reaction < 0.1 N; MuJoCo wrench check: axis moment = qfrc_inverse to 1e-15; gravity droop direction matches MuJoCo.",
        "Material model: mass fraction 0.41 vs 0.43 from the slicer's filament estimate; PETG gives identical stresses and 1.6x the deflection.",
        "Mesh type: coarse 7 mm tets give 1.3-1.6x the stress of 1.8 mm bricks on the same plate (shell fraction averaged over elements 4x the wall thickness); yoke-hole layer SF 1.8 (tets) vs 3.1 (bricks) at stall: the tet value is the conservative bound behind the MARGINAL horn-hole verdict.",
        "Known limits: sharp corners (ear root, rail steps) do not converge (singular) and are reported at the 99.9th percentile; staircase surfaces over-predict corner stress; strengths are datasheet values, not measured: see the physical test plan.",
    ], FIG / "credibility.png")
    text_slide("Recommendations", [
        "1. Hold the base down at its 4 corners (plate: #8 wood screws into 18 mm board, or M4 inserts; or screw it into one large plywood sheet that carries the board). Rear clamps cannot work: the base lifts about the rear edge.",
        "2. Pan axis >= max(100 mm, border + 50 mm) from the board edge: one-sided shoulder torque at all 128 poses and the -58 deg lift soft limit respected.",
        "3. Spring ear: root gusset (done in print-kit-split), 6 perimeters, spring below 45 N; or an eye bolt through the rail.",
        "4. Leader: limit the hand force to about 10 N or add a rib / 6 perimeters to the forearm yoke.",
        "5. Splice: washers under all M3 heads, 0.25 N.m, re-torque after 24 h; 6 bolts per rail or dowel pins if the stall slip margin must stay above 1.5.",
        "6. Command the IK player with torque-feasible accelerations only (about 6-20 rad/s^2); the written AMAX needs 9 N.m at the shoulder.",
        "7. Measure the servo backlash (pan first) before accepting the placement budget; the paper budget is 13 mm worst case.",
    ], FIG / "recommendations.png")
    text_slide("Backlash measurement (run by the user, never without the user at the arm)", [
        "Setup: base screwed down, dial indicator (0.01 mm) on a magnetic base on the table (or ruler + phone camera, +-0.5 mm), spring scale 5-10 N; test each joint at the far pose (pan 0, lift 72, elbow -68, wrist 25 deg, spring fitted).",
        "A. Torque off: pull the gripper tip to +5 N, 0, -5 N, 0 (3 cycles), read the gauge at 0, +-1, +-2, +-5 N. The jump of the reading around 0 N = lash (gear train + horn + printed parts); the slope outside = elastic compliance (forearm FE: 1 mm per 10 N).",
        "B. Torque on, lowest speed: command the joint to the target from below (start >= 5 deg away), wait 2 s, read; then from above; 5 times each, alternating. CSV: joint,approach,dial_mm,lever_mm.",
        "C. Pan: read tangentially at the tip; it has no gravity preload, so expect the largest random play.",
        "D. Touch the 4 board corners + centre twice from two directions, mark with a pencil: the spread is the real placement error (paper budget 13 mm worst case, 7 mm RSS).",
        "E. python src/robot/analysis/structural/backlash_analyze.py readings.csv prints lash per joint (mm, deg), repeatability and the far-square error.",
        "F. Accept if the far-square RSS is below about 5 mm; otherwise approach every target from the same side, or compensate in software; record in RESULTS.md.",
    ], FIG / "backlash.png")
    text_slide("Physical test plan", [
        "1. Print one forearm, clamp the horn end, hang 0.5 / 1 / 2 kg at the pocket: predicted tip deflection 0.99 mm per 10 N (upper arm 0.69 mm), max shell stress 2.4 MPa per 10 N; deviation > 25% means the infill model needs recalibration. PETG 1.6x.",
        "2. Horn screws: hang 1.5 kg at 0.2 m (= 2.94 N.m stall) for 10 min: no rotation, no cracks around the 4 holes.",
        "3. Servo stall against a fixed stop at the far pose (current-limited): look for cracks, log current and case temperature.",
        "4. Spring: measure the rate (0.302 N/mm expected), 24 h at the hard-stop length (173 mm, 31 N): ear creep and root crack.",
        "5. Base: 4 corner screws, pull the TCP with a 50 N scale up and sideways: no lift-off; try the 2 rear clamps to see them fail at 15-20 N.",
        "6. Backlash: dial indicator at the TCP, procedure on the next slide (docs section 9); compare with 13 / 7 mm.",
        "7. Thermal: thermocouple on the shoulder pocket wall and servo case during 20 min of pick-and-place; stop at 50 C wall.",
        "8. Splice: hang 2 kg at the pocket, re-torque after 24 h, read the sag change and any rattle; +-5 N for slip.",
    ], FIG / "test_plan.png")
    order = [("01-01_overview", FIG / "overview.png", "Answer: the links will not break (stall stresses 3-5 MPa vs 45 MPa, in-plane SF >= 9), but the planned base WILL tip: the 250 mm plate free-standing or with 2 rear clamps fails every case. Fix = 4 corner hold-downs (<= 72 N per fastener) and the pan axis 100 mm from the board. Marginal: spring-ear root, horn holes at stall, leader hand force > 11 N, splice slip. Green = pass, amber = conditional, red = fail."),
             ("02-01_stress_upper", FIG / "stress_upper_e140_150_sp_v15_vox1.5_PLA.png", "Upper arm +140 (follower, CalculiX, PLA with shell + gyroid): max principal stress in the shell, top and side views, far-reach case with spring (1.2 MPa), servo stall down and TCP pushed in (3-4.6 MPa). Highest in the bottom skin around the yoke and at the rail-to-end steps, as beam theory says; the servo pocket end is nearly unloaded."),
             ("02-02_stress_fore", FIG / "stress_fore_e140_150_v15_vox1.5_PLA.png", "Forearm +150: same cases. Rails 1.2 MPa operating, 2.3-3.3 MPa at stall; yoke 1.8-4.4 MPa. Layer SF >= 3.6 everywhere."),
             ("03-01_ear", FIG / "ear_gusset.png", "Spring ear on the upper arm: the first ear (v1) has a sharp root; its hot spot gets worse as the mesh is refined (SF 5.0 at 2.4 mm, 2.2 at 1.5 mm, target 3 sustained). The print kit's gusseted ear gains 1.5-1.7x at equal mesh (8.7 at 2.4 mm), and at 1.8 mm with all 11 follower cases the ear root layer SF is 9.7 sustained and 7.3-8.2 at servo stall (weakest anywhere on the arm: yoke holes 3.0 at stall)."),
             ("03-02_bracket", FIG / "bracket.png", "Shoulder bracket with the spring post (CalculiX): in-plane SF >= 5.8 and layer SF >= 3.9 at servo stall, post SF 16 / 11 at the 27 N spring load; but at the 100 N design load the flange layer SF is 0.8: keep the spring below about 45 N (it peaks at 31 N at the lift hard stop)."),
             ("04-01_convergence", FIG / "convergence.png", "Mesh convergence on the forearm with three brick sizes: rail stress is converged (2.28 -> 2.29 MPa), the yoke hole hot spot scatters +-12% (staircase), the distal rotation approaches the hand-beam value."),
             ("04-02_hand_vs_fe", FIG / "hand_vs_fe.png", "Every load case: hand beam (rasterised STL sections with shell and infill) against the CalculiX rail stress: median difference 10%, 82% of cases within 30%, worst +87% (upper arm lateral stall at the mid pose)."),
             ("04-03_credibility", FIG / "credibility.png", "Credibility checks and known limits: convergence, hand beams, CalculiX vs scikit-fem (displacements agree to 7e-7), equilibrium, mass check, PETG."),
             ("05-01_stability_fix", RESULTS / "stability/slide_stability_fix.png", "Base stability at +140/+150: the plate must be held down at its 4 corners. Cells = required pull per fastener against capacity (#8 wood screw 250 N pull, M4 insert 600 N, C-clamp 500 N); free-standing and 2 rear clamps fail; 4 corner screws or inserts pass with <= 72 N; a 600x600 sheet needs its own corner screws."),
             ("05-02_tipping_sf", RESULTS / "stability/tipping_sf_ext150.png", "Tipping safety factors per case without and with the clamps (+150 bracket): everything below 2 except the static case with clamps."),
             ("06-01_tcp_budget", FIG / "tcp_budget.png", "Placement budget over the 8x8 board: +-0.5 deg backlash of all four joints stacks to 13 mm at the far squares (pan joint dominates, 5.8 mm), link sag up to 3.3 mm, shoulder torque changes sign at 6 near squares and the elbow never does. Measure the real backlash."),
             ("06-02_spring_signfix", FIG / "spring_signfix.png", "Spring sign flips come from gravity, not the spring: preload only drives the net torque to zero. Moving the pan axis from 70 to 100 mm from the board edge makes the shoulder torque one-sided at all 128 poses (spring unchanged) and keeps the lift above -49.5 deg."),
             ("07-01_splice", FIG / "splice.png", "Two-piece links. Friction-grip version (shown): bolts, plates, tenon SF >= 14 but slip SF 2.3-4.8 as tightened and half of that after PLA relaxation, 20 mrad (9 mm at the TCP) if it slips: superseded. Bearing version (print-kit-fixes, 3 mm reamed dowels): bearing SF >= 14.7, pin shear 55, 0.4 mrad / 0.17 mm at the TCP at stall, PASS if reamed to zero slop."),
             ("08-01_recommendations", FIG / "recommendations.png", "Recommendations in priority order."),
             ("08-02_test_plan", FIG / "test_plan.png", "Physical test plan with FE predictions to compare against."),
             ("08-03_backlash", FIG / "backlash.png", "Backlash measurement procedure for the real arm (dial gauge at the TCP, reversing loads per joint, then the analysis script); added to the build checklist.")]
    for name, src, text in order:
        if Path(src).exists():
            shutil.copy(src, FEH / f"{name}.png"); (CAP / f"{name}.txt").write_text(text + "\n")
        else:
            print("missing", src)
    print(len(list(FEH.glob("*.png"))), "slides")


if __name__ == "__main__":
    build()
