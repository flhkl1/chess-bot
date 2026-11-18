"""Deck for the diagonal-camera recommendation. python deck2.py  (needs comp_*.json, diag_pose_reliability.json, mount_*.json, figs2/, figs/)"""
import json
import shutil
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import figs3
from deck import caption, table_slide, text_slide  # noqa: F401  (OUT is results/pieces/camera/feh)
from deck import OUT

R = Path("results/pieces/camera")
SIZES = ["30.9", "45", "57"]
O = {s: json.load(open(R / f"comp_{s}.json")) for s in SIZES}
E = json.load(open(R / "diag_pose_reliability.json"))
M = {s: json.load(open(R / f"mount_{s}.json")) for s in SIZES if (R / f"mount_{s}.json").exists()}


def best(s):
    return figs3.best(O[s])[0]


def stats(s):
    ro, rd = np.array(E[s]["reliability_overhead"]), np.array(E[s]["reliability_diagonal"])
    return dict(better_d=float((rd > ro).mean()), ro=ro, rd=rd, o_zero=float((ro < 0.3).mean()), d_zero=float((rd < 0.3).mean()), both=float(((ro >= .6) & (rd >= .6)).mean()))


def setback(s):
    """smallest tested pole setback (mm behind the lens) with pole and boom >= 50 mm from the arm volume"""
    name = best(s)[0]
    for b, r in M[s][name]["by_setback"].items():
        if r["pole"] >= 50 and r["boom"] >= 50:
            return int(b), r
    return None, None


def mirror_key(name):
    p = name.split("_")
    p[2] = "45" if p[2] == "315" else "315"
    return "_".join(p)


def offsets(s):
    n, v = best(s)
    c = O[s]["meta"]["cell"]
    x, y, z = v["lens"]
    return y - (70 + 8 * c), abs(x) - 4 * c, c


def lens_text(s):
    n, v = best(s)
    x, y, z = v["lens"]
    return x, y, z, v


def main():
    for f in list(OUT.glob("*.png")) + list((OUT / "captions").glob("*.txt")):
        f.unlink()
    # ---------------- 00 overview with top-down
    fig = plt.figure(figsize=(17.5, 8.4))
    axt = fig.add_axes([0.0, 0.0, 0.5, 1.0]); axt.axis("off")
    x1, y1, z1, v1 = lens_text("30.9"); x2, y2, z2, v2 = lens_text("45"); x3, y3, z3, v3 = lens_text("57")
    S = {s: stats(s) for s in SIZES}
    sb, _ = setback("30.9")
    body = (
        "Put the diagonal camera BEYOND THE FAR-RIGHT CORNER of the board:\n"
        "the corner on White's side and the robot's right (a-file side), looking diagonally\n"
        "across the board toward the arm, about 48-50 deg down. The overhead camera stays.\n"
        "WARNING: with the board 70 mm from the pan axis the fixed overhead camera (also the pi0.5 input) has only\n"
        "   97% / 61% / 34% of the squares in frame at 30.9 / 45 / 57 mm; the near ranks fall out of its view.\n\n"
        "Lens position (mm; pan axis = origin, +x = robot's right, +y away from the arm):\n"
        f"   30.9 mm squares: ({x1:.0f}, {y1:.0f}, {z1:.0f}), tilt {v1['tilt']:.0f} deg\n"
        f"   45 mm squares:   ({x2:.0f}, {y2:.0f}, {z2:.0f}), tilt {v2['tilt']:.0f} deg\n"
        f"   57 mm squares:   ({x3:.0f}, {y3:.0f}, {z3:.0f}), tilt {v3['tilt']:.0f} deg\n"
        "   (near edge of the board 70 mm from the pan axis, board centred on x = 0)\n"
        f"   i.e. about {np.mean([np.linalg.norm(np.array(best(q)[1]['lens']) - [0, O[q]['meta']['board_cy'], 23.5]) / (8 * O[q]['meta']['cell']) for q in SIZES]):.1f} board-widths from the board centre, {offsets('30.9')[0] / offsets('30.9')[2]:.1f} / {offsets('45')[0] / offsets('45')[2]:.1f} / {offsets('57')[0] / offsets('57')[2]:.1f} squares\n"
        "   outside the corner in each direction (30.9 / 45 / 57), elevation 45 deg from the board centre.\n\n"
        "Why: with the board 70 mm from the pan axis, the fixed overhead camera has the\n"
        f"   near ranks out of frame: it sees {100 * O['30.9']['overhead']['inframe']:.0f}% / {100 * O['45']['overhead']['inframe']:.0f}% / {100 * O['57']['overhead']['inframe']:.0f}% of the squares\n"
        "   (30.9 / 45 / 57 mm) and reads the rest from 55-80 deg, its weak angle.\n"
        "   From the far corner the diagonal camera reads the near ranks at 45-50 deg.\n"
        f"   Fused PROXY score (measured unseen-set accuracy at each square's viewing angle x visibility, best camera per\n"
        f"   square, an optimistic oracle): {100 * E['30.9']['J_overhead']:.0f}% -> {100 * E['30.9']['J_fused']:.0f}% (30.9), "
        f"{100 * E['45']['J_overhead']:.0f}% -> {100 * E['45']['J_fused']:.0f}% (45), {100 * E['57']['J_overhead']:.0f}% -> {100 * E['57']['J_fused']:.0f}% (57).\n"
        f"   Squares neither camera sees well (score < 0.3): 30.9 {', '.join(E['30.9']['uncovered_squares']) or 'none'}; 45 {', '.join(E['45']['uncovered_squares']) or 'none'}; 57 {', '.join(E['57']['uncovered_squares']) or 'none'}.\n"
        "   The diagonal camera is the better one on "
        f"{100 * S['30.9']['better_d']:.0f}% / {100 * S['45']['better_d']:.0f}% / {100 * S['57']['better_d']:.0f}% of squares.\n\n"
        "CHOICE for you: far-right (chosen) keeps the stand off a right-handed human's moving-hand side. The far-left\n"
        "   mirror scores within about 0.01 of it (lens x changes sign; recheck the arm clearance there).\n\n"
        f"Mount: clamp a pole about {sb if sb is not None else 80} mm behind the lens (further out along the diagonal) with a\n"
        "   horizontal boom to the lens: keeps the stand >= 50 mm and the lens >= 60 mm\n"
        "   from where the extended arm works. Details: slides 11-12.\n"
        "Caveats: arm poses and the angle-quality curve are approximations (slide 13).")
    fig.text(0.50, 0.97, "Where to put the diagonal camera", fontsize=19, fontweight="bold", va="top")
    fig.text(0.50, 0.91, body, fontsize=8.8, va="top", linespacing=1.38)
    figs3.topdown(O["30.9"], "30.9", str(R / "swept70_ext_30.9.npz"), None, ax=(ax := fig.add_axes([0.075, 0.06, 0.42, 0.88])))
    fig.savefig(OUT / "00_overview_answer.png"); plt.close(fig)
    caption("00_overview_answer", "The answer. Diagonal camera beyond the far-right corner (White's side, robot's right, a-file side), lens about 1.5 board-widths from the board centre, 45 deg elevation, tilted about 48-50 deg down; the overhead camera stays at Kripner's pose. Left: top-down plan for 30.9 mm squares (pan axis at the origin, robot's left on the page's left, extended arm working volume in pink). Lens positions for 30.9, 45 and 57 mm boards are in the text; slide 12 has pixel targets.")
    # ---------------- per-square slides
    order = []
    for i, s in enumerate(SIZES):
        shutil.copy(R / "figs2" / f"squares_{s}.png", OUT / f"{1 + i:02d}_per_square_{s}mm.png")
        st = S[s]
        caption(f"{1 + i:02d}_per_square_{s}mm", f"Per-square view quality for {s} mm squares, overhead camera fixed at Kripner's pose and the recommended diagonal camera. Reliability = in frame x not hidden by the arm at READY x P(piece at least 50% visible with head visible) x measured accuracy at the local viewing elevation. Rank 8 at the bottom (arm side), file h on the left. The overhead camera has {100 * st['o_zero']:.0f}% of squares below 30% reliability (mostly the near ranks, out of frame or behind the arm); the diagonal camera {100 * st['d_zero']:.0f}%. The diagonal camera wins on {100 * st['better_d']:.0f}% of squares; both are at least 60% on {100 * st['both']:.0f}%.")
    for i, s in enumerate(SIZES):
        shutil.copy(R / "figs2" / f"jmap_{s}.png", OUT / f"{4 + i:02d}_placement_sweep_{s}mm.png")
        caption(f"{4 + i:02d}_placement_sweep_{s}mm", f"Gain in fused reliability (percentage points over the overhead camera alone) for every diagonal-camera placement, {s} mm squares: elevation 40-55 deg by azimuth, lens distance fitted so the board and king height fit the 74.9 deg rectified view with 2% margin. x marks lens closer than 60 mm to the extended arm's working volume. Far corners (azimuth 45 and 315) at 45-55 deg win; arm-side placements are blocked or weaker; side-on is worse and close to the arm.")
    for i, s in enumerate(SIZES):
        shutil.copy(R / "figs2" / f"topdown_{s}.png", OUT / f"{7 + i:02d}_top_down_{s}mm.png")
        caption(f"{7 + i:02d}_top_down_{s}mm", f"Top-down plan for {s} mm squares, seen from above standing behind the robot (robot's left on the page's left; file h on the left). Pink: extended arm working volume (sampled poses with the tip over the board). Star: the fixed overhead camera at Kripner's pose. Orange: best diagonal placement; grey: runners-up (the mirror corner is nearly as good).")
    # ---------------- 10 fusion rule
    body = (
        "Per square, per snapshot (arm at READY, no hand over the board):\n\n"
        "1. Each camera crops the square from its own calibrated view (the board model gives the\n"
        "   square corners in each image) and gets class probabilities p_o, p_d from the same model.\n"
        "2. Weights come from the per-square reliability tables in diag_pose_reliability.json\n"
        "   (r_o, r_d in 0-1: in frame, arm-free, piece visible, good viewing angle):\n"
        "      drop a camera on a square when r < 0.3 (out of frame, behind the arm, or mostly hidden)\n"
        "      otherwise  log p = ( r_o log p_o + r_d log p_d ) / ( r_o + r_d ).\n"
        "3. Occupancy and colour: same weighted vote (the diagonal view sees bases and colour on the near ranks,\n"
        "   the overhead view sees the far ranks and the middle without perspective).\n"
        "4. Ask the wrist camera (#21) for a second look when: the two cameras both have r >= 0.6 but disagree\n"
        "   on the top class; or the fused top probability is below 0.7; or only one camera has r >= 0.3 and its\n"
        "   top probability is below 0.85. The diagonal camera alone covers the squares the overhead cannot.\n"
        "5. Between moves, compare with the previous board and the legal-move set before trusting any change\n"
        "   (single-square flips that are not a legal move are re-read).\n\n"
        "Where each camera wins (see slides 01-03): the overhead camera on the squares closest to the diagonal camera\n"
        "(the diagonal camera sees those from a steep angle), the diagonal camera\n"
        "everywhere else, above all the near ranks. On larger boards the overhead camera covers less and less\n"
        "(slides 02-03), so the diagonal camera carries most of the board.\n"
        "Untested: independence of the two cameras' errors; the weights are a starting point to tune on photos from\n"
        "the two real cameras once both are calibrated.")
    text_slide("10_fusion_rule", "How to fuse the two views per square", body,
               "Proposed per-square fusion: reliability-weighted log-probabilities with a drop threshold, then a wrist-camera second look when the cameras disagree or the fused probability is low. Reliability tables for the three board sizes are saved in results/pieces/camera/diag_pose_reliability.json (index [rank-1][file a..h]). The rule and weights are a proposal, not tuned on real two-camera photos.", size=10.5)
    # ---------------- 11 pose table
    head = ["", "30.9 mm squares (king 63)", "45 mm (king 75)", "57 mm (king 95)"]
    rows = []
    def r(label, f):
        rows.append([label] + [f(s) for s in SIZES])
    r("Lens (x, y, z) mm; pan axis = origin, +x = robot's right, +y away from arm", lambda s: "%.0f, %.0f, %.0f" % tuple(best(s)[1]["lens"]))
    r("Beyond the far edge / outside the a-file side edge (mm)", lambda s: "%.0f / %.0f" % (best(s)[1]["lens"][1] - (70 + 8 * O[s]["meta"]["cell"]), abs(best(s)[1]["lens"][0]) - 4 * O[s]["meta"]["cell"]))
    r("Optical-axis tilt below horizontal / elevation from board centre", lambda s: "%.0f / %.0f deg" % (best(s)[1]["tilt"], best(s)[1]["elev"]))
    r("Aim", lambda s: "board centre, then tilted so the board fills the frame")
    r("Board corners in the rectified 1280x720 view (a1, h1, h8, a8)", lambda s: "(%s)" % ", ".join("%d,%d" % tuple(c) for c in best(s)[1]["corners"]))
    r("Squares the overhead camera has in frame", lambda s: "%.0f%%" % (100 * O[s]["overhead"]["inframe"]))
    r("Fused reliability: overhead alone -> with diagonal", lambda s: "%.0f%% -> %.0f%%" % (100 * E[s]["J_overhead"], 100 * E[s]["J_fused"]))
    r("Squares at >= 70% reliability with both cameras", lambda s: "%.0f%%" % (100 * best(s)[1]["cover70"]))
    r("Lens to extended-arm working volume", lambda s: "%.0f mm" % best(s)[1]["lens_clear"])
    r("Pole setback behind the lens / pole and boom clearance", lambda s: ("%d mm / %.0f, %.0f mm" % (setback(s)[0], setback(s)[1]["pole"], setback(s)[1]["boom"])) if s in M and setback(s)[0] is not None else "n/a")
    r("Mirror option (far-left corner): lens x, score vs chosen", lambda s: "%+.0f (%.3f vs %.3f)" % (-best(s)[1]["lens"][0], O[s]["diag"][mirror_key(best(s)[0])]["J"], best(s)[1]["J"]) if mirror_key(best(s)[0]) in O[s]["diag"] else "n/a")
    table_slide("11_pose_table", "Recommended diagonal-camera pose by board size (extended arm, board 70 mm from the pan axis)", head, rows,
                "Recommended pose for the diagonal camera at three board sizes. The lens sits outside the far-right corner (a-file side) at 45 deg elevation from the board centre; scale with the board. Pixel targets are in the rectified 74.9 deg 1280x720 view (undistorted), corner order a1, h1, h8, a8: a1 bottom (nearest the lens), h1 right, h8 top, a8 left. The mirror corner (far left) scores within 0.01.",
                widths=[0.32, 0.23, 0.23, 0.22], size=8.5,
                foot="Clearance uses sampled arm poses (tip over the board, no IK), so it is conservative; READY = Kripner's joint angles on the extended arm.\nFusion objective: mean over squares of the better camera's reliability.")
    # ---------------- 12 mounting
    body = (
        "Stand: a table clamp (or a heavy base) with a vertical pole, and a horizontal boom to the camera. Official\n"
        "SO-ARM100 camera mounts cannot be used: they stand beside the arm base (lens about 116 mm out) at one fixed pose.\n\n"
        f"1. Mark the far-right corner of the playing area (White's side, a-file side). Move {offsets('30.9')[0]:.0f} / {offsets('45')[0]:.0f} / {offsets('57')[0]:.0f} mm beyond the far edge and the same\n"
        "   distance outside the a-file edge (30.9 / 45 / 57 mm squares): that is where the lens goes (table plan: slides 07-09).\n"
        "2. Pole base set back along the same diagonal, away from the board, by the setback in slide 11 (30.9 mm squares\n"
        "   need the most), so the pole and boom stay at least 50 mm from where the arm works. Do not stand the pole under the\n"
        "   lens on a small board (it comes within a few mm of the arm's sampled sweep).\n"
        f"3. Lens height from the table: {z1:.0f} / {z2:.0f} / {z3:.0f} mm for 30.9 / 45 / 57 mm squares. Boom horizontal, camera on its end.\n"
        f"4. Tilt the optical axis {v1['tilt']:.0f} / {v2['tilt']:.0f} / {v3['tilt']:.0f} deg below horizontal, yaw so the lens looks at the board centre\n"
        "   (45 deg off the arm axis, toward the arm and the robot's right).\n"
        "5. Check in the live (undistorted) view: the board is a diamond: a1 at the bottom, h8 at the top, a8 left, h1 right,\n"
        "   all four corners at least 2% inside the frame (slide 11 has pixel targets). Re-aim before you calibrate, because the\n"
        "   ChArUco calibration (#35) then fixes the exact pose. Fix focus (no autofocus).\n\n"
        "Avoid:\n"
        "  - the arm's working volume: lens at least 60 mm, pole and boom at least 50 mm away; check by hand-jogging the arm\n"
        "    over the far corner squares (a1, h1) with the camera mounted;\n"
        "  - the human's hands: the stand is on White's side, at the human's left (away from a right-handed player's moving hand);\n"
        "    keep it clear of the piece paths (corner, not the middle);\n"
        "  - glare: the board is viewed at about 50 deg, so a lamp above and behind the camera reflects off a glossy board straight\n"
        "    into the lens. Use a matt board, or put lamps to the side of the diagonal axis;\n"
        "  - shaking: a long thin boom wobbles; use a stiff boom, tape the cable, and re-calibrate if it is bumped.\n"
        "Assumed camera: the same lens as the overhead one (rectified 74.9 deg HFOV, 1280x720); the diagonal camera's own model is not\n"
        "recorded in the repo. If it differs: keep the elevation and azimuth, and slide the camera along the line from the board centre\n"
        "(toward it for a narrower lens, away for a wider one) until the board plus king height fits the frame with 2% margin.\n"
        "Moving closer reduces the arm clearance: recheck lens >= 60 mm and pole/boom >= 50 mm by hand-jogging the arm.\n"
        "Tray and clock: the arm's working volume here already includes 80 mm outside the playing area on every side; if you put a\n"
        "captured-piece tray or clock button near the camera corner, move them to the other sides.")
    text_slide("12_mounting_instructions", "Mounting the diagonal camera", body,
               "Mounting steps for the recommended diagonal camera, what to avoid (arm path, human, glare) and the pole/boom clearance rule. The pole is set back from the lens so the stand itself clears the arm. Assumption: same camera model as the overhead one.", size=10)
    # ---------------- 13 caveats
    body = (
        "What is assumed:\n"
        "  - Overhead camera stays at Kripner's pose: lens (116, 31, 392) mm relative to the pan axis, rectified 74.9 deg, 1280x720.\n"
        "  - Extended SO-101 (+50 mm links, src/robot/arms), board centred on x = 0, near edge 70 mm from the pan axis.\n"
        "  - Arm at READY when the board is read. READY/HOME use Kripner's joint angles on the extended arm (the tip is higher and\n"
        "    farther than his); the arm team will define the real READY, so re-run `complement.py` with it.\n"
        "  - Piece shapes: Poly Haven Staunton scaled to Kripner's measured heights, king 63 / 75 / 95 mm for 30.9 / 45 / 57 mm squares.\n\n"
        "What is measured vs modelled:\n"
        "  - Occlusion: simulated, validated against a z-buffer (slide 18) and against real video frames (slide 16).\n"
        "  - Recognition angle: the measured accuracy-vs-elevation curve of the multiset ViT-S on unseen sets (peak 35-50 deg, weak above 55),\n"
        "    applied to the elevation of the camera seen from each SQUARE. The curve was measured against the board-centre elevation of\n"
        "    whole photos, so applying it per square is an approximation. A training run with overhead photos may flatten it.\n"
        "  - The fused 'best of two' score assumes you can pick the better camera per square; real fusion will do a little worse.\n"
        "  - Clearance uses sampled poses (no IK), so it may reject placements the real arm would never reach.\n"
        "Earlier in the study (slides 14-17): occlusion falls with elevation; corner views overlap pieces 2.4x less than side-on at 45 deg;\n"
        "the overhead camera's own 57 deg elevation sits where unseen-set accuracy falls (69%).")
    text_slide("13_assumptions_and_limits", "Assumptions and limits", body, "What the numbers rest on and where they are weak.", size=10)
    # ---------------- background
    for src, dst, cap in (("fig_heatmap.png", "14_occlusion_heatmap", "Background: occlusion by neighbouring pieces over elevation and azimuth on Kripner's board (300 real positions): corner azimuths overlap pieces less between 35 and 55 deg."),
                          ("fig_tradeoff.png", "15_occlusion_vs_accuracy", "Background: simulated occlusion falls with elevation; measured accuracy on unseen sets peaks at 35-50 deg and falls above 55 deg (bands = 95% CI)."),
                          ("fig_sim_vs_real.png", "16_simulator_vs_real", "Does the simulator line up with reality? On held-out video frames, pieces the simulator calls under 50% visible are misread 10% of the time against 1.4% when at least 95% visible; hidden heads 14.6% vs 2.0%. Fenit (unseen sets) shows no such relation: appearance dominates there."),
                          ("fig_sensitivity.png", "17_sensitivity_piece_height", "Sensitivity of occlusion to piece height and standoff distance (Kripner's board).")):
        shutil.copy(R / "figs" / src, OUT / f"{dst}.png")
        caption(dst, cap)
    v = json.load(open(R / "validate.json"))
    fig, ax = plt.subplots(figsize=(6.5, 6))
    for rr in v:
        ax.scatter(rr["vis_ref"], rr["vis_mine"], s=18, label=f"elev {rr['elev']}, az {rr['az']}: mean |diff| {rr['mean_abs_diff']:.3f}, max {rr['max_abs_diff']:.3f}")
    ax.plot([0.3, 1], [0.3, 1], "k--", lw=1); ax.set_xlabel("brute-force z-buffer visible fraction"); ax.set_ylabel("mask-painter visible fraction")
    ax.legend(fontsize=7); ax.set_title("Renderer validation (per piece)"); fig.tight_layout(); fig.savefig(OUT / "18_renderer_validation.png"); plt.close(fig)
    caption("18_renderer_validation", "The fast occlusion method against an independent per-pixel z-buffer on three scenes: mean absolute difference 0.000-0.005 in visible fraction.")


if __name__ == "__main__":
    main()
