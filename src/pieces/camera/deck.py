"""Build the feh deck (results/pieces/camera/feh): text/table slides here; plot slides come from figs.py / figs2.py.
python deck.py"""
import json
import shutil
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from geom import BOARD_TOP, Cam, KRIPNER, board_corners_px

R = Path("results/pieces/camera")
OUT = R / "feh"
(OUT / "captions").mkdir(parents=True, exist_ok=True)
G = {g["name"]: g for g in json.load(open(R / "final_cams.json"))}
GE = {g["name"]: g for g in json.load(open(R / "final_cams_ext30.json"))}
G5 = {g["name"]: g for g in json.load(open(R / "final_cams_stock50.json"))}
G5E = {g["name"]: g for g in json.load(open(R / "final_cams_ext50.json"))}
X = {}
for f in ("final_cams_extra_stock.json", "final_cams_extra_ext.json"):
    if (R / f).exists():
        for g in json.load(open(R / f)):
            X.setdefault(g["name"], []).append(g)
REF = board_corners_px(Cam(KRIPNER["t"], KRIPNER["look_at"]))


def shift(g):
    return float(np.linalg.norm(board_corners_px(Cam(g["lens"], g["look_at"])) - REF, axis=1).mean())


def tilt(g):
    d = np.array(g["look_at"]) - np.array(g["lens"])
    return float(np.degrees(np.arctan2(-d[2], np.hypot(d[0], d[1]))))


def pc(x):
    return f"{100 * x:.1f}%"


def acc(g, k="acc_hard"):
    a = g[k]
    return f"{a[0]:.0f}% [{a[1]:.0f}-{a[2]:.0f}]"


def caption(name, text):
    (OUT / "captions" / f"{name}.txt").write_text(text.strip() + "\n")


def text_slide(name, title, body, cap, size=12.5):
    fig = plt.figure(figsize=(13, 7.3))
    fig.text(0.04, 0.95, title, fontsize=19, fontweight="bold", va="top")
    fig.text(0.04, 0.88, body, fontsize=size, va="top", family="DejaVu Sans", linespacing=1.45)
    fig.savefig(OUT / f"{name}.png"); plt.close(fig)
    caption(name, cap)


def table_slide(name, title, head, rows, cap, widths=None, size=8.5, foot=""):
    import textwrap
    widths = widths or [1 / len(head)] * len(head)
    fig = plt.figure(figsize=(15, 8.4))
    fig.text(0.02, 0.97, "\n".join(textwrap.wrap(title, 85)), fontsize=15, fontweight="bold", va="top")      # long titles wrap onto two lines instead of clipping
    ax = fig.add_axes([0.01, 0.07, 0.98, 0.80]); ax.axis("off")
    wrap = lambda t, w: "\n".join(textwrap.wrap(str(t), max(8, int(w * 165))) or [""])  # noqa: E731
    cells = [[wrap(t, w) for t, w in zip(r, widths)] for r in rows]
    hd = [wrap(t, w) for t, w in zip(head, widths)]
    t = ax.table(cellText=cells, colLabels=hd, loc="upper center", cellLoc="left", colWidths=widths)
    t.auto_set_font_size(False); t.set_fontsize(size)
    nl = [max(c.count("\n") + 1 for c in hd)] + [max(c.count("\n") + 1 for c in r) for r in cells]
    unit = 0.80 / (sum(nl) + 0.6 * len(nl))
    for (r, c), cell in t.get_celld().items():
        cell.set_height(unit * (nl[r] + 0.6))
        cell.set_edgecolor("#cbd5e0")
        if r == 0:
            cell.set_facecolor("#2d3748"); cell.get_text().set_color("white"); cell.get_text().set_fontweight("bold")
        elif r == 1:
            cell.set_facecolor("#fefcbf")
    fig.text(0.02, 0.05, foot, fontsize=8.5, va="top")
    fig.savefig(OUT / f"{name}.png"); plt.close(fig)
    caption(name, cap)


def main():
    k, a, c1, c2, b1, b2 = (G[n] for n in ("kripner", "A_corner225_e45", "C_corner135_e45", "C_far315_e45", "B1_small_move_e47", "B2_smaller_move_e52"))
    # ---- 00 overview
    body = (
        "FIRST CHOICE (option C): keep the policy camera where it is and ADD a second, perception-only camera.\n"
        f"   Lens 206 mm to the robot's LEFT of the arm-base axis (x = -206), 32 mm in front of it (y = 32), 315 mm above the table.\n"
        f"   Aim at the board centre: 45 deg down, i.e. the camera looks diagonally across the board from the arm-side left corner.\n"
        f"   Expected: {pc(c1['lt80'])} of pieces under 80% visible (current camera {pc(k['lt80'])}), head/base lost {pc(c1['lost'])},\n"
        f"   reading {acc(c1)} of pieces on unseen sets (current camera {acc(k)}), {c1['acc_easy'][0]:.0f}% on styles the model has seen.\n"
        f"   Needs a camera with >= 77 deg horizontal FOV (16:9) and a clamp + pole + boom (not an official part). Arm clearance {c1['arm']['lens_to_swept_mm']:.0f} mm (stock), {GE['C_corner135_e45']['arm']['lens_to_swept_mm']:.0f} mm (extended).\n\n"
        "IF ONLY ONE CAMERA (option B): move the policy camera to lens (191, -55, 385) mm, optical axis 52 deg down, yaw 7 deg to the robot's left\n"
        f"   (elevation seen from the board centre {b1['elev_pose']:.0f} deg). Board corners move {shift(b1):.0f} px on average in the 1280x720 image, so the policy input changes.\n"
        f"   Expected {acc(b1)} on unseen sets (was {acc(k)}), but {pc(b1['lt80'])} of pieces under 80% visible (was {pc(k['lt80'])}).\n\n"
        "WHY NOT HIGHER: the simulator says occlusion keeps falling as the camera rises (0% above 75 deg), but our recognition model reads\n"
        "   unseen sets worst from above (61-66% overhead; about 69% at the current 57 deg; 86% at 40-45 deg). Occlusion at the current\n"
        "   camera is already tiny, so the case for lowering it rests on the measured accuracy curve, not on hidden pieces.\n"
        "   A corner view (azimuth 45/135/225/315) has 2.4x fewer overlapping pieces than a side-on view at 45 deg.\n\n"
        "Also: the current camera is at 57 deg elevation seen from the board centre (66 deg is only the optical-axis tilt), 29 deg off side-on.\n"
        "   Read the board with the arm at READY, never folded: the folded HOME pose hides 31% of the squares from today's camera.\n"
        "   Bigger board (50 mm squares, king 95 mm): same angles; scale the lens to z = 495 mm and x = +-333 mm (slides 08-10).")
    text_slide("00_overview_answer", "Where to put the overhead camera", body,
               "The answer. First choice: keep the policy camera, add a perception-only camera at the arm-side left corner, 45 deg down, lens (-206, 32, 315) mm in the arm-base frame. Single-camera fallback: move the policy camera to (191, -55, 385) mm, 52 deg tilt. Simulated occlusion (300 real positions, Staunton meshes) plus the measured accuracy-vs-elevation curve; details on the next slides.", size=11)
    # ---- 01 options table
    head = ["", "Current (Kripner)", "B  move policy camera a little", "A  move policy camera to best view", "C1  2nd camera, arm-side corner (FIRST)", "C2  2nd camera, far corner"]
    rows = [
        ["Lens (x, y, z) mm; arm base = origin, +x = robot's right", "116, 31, 392", "191, -55, 385", "206, 32, 315", "-206, 32, 315", "206, 444, 315"],
        ["Optical axis tilt / elevation seen from board centre / azimuth", f"{tilt(k):.0f} / {k['elev_pose']:.0f} / {k['az_pose']:.0f} deg", f"{tilt(b1):.0f} / {b1['elev_pose']:.0f} / {b1['az_pose']:.0f} deg", f"{tilt(a):.0f} / {a['elev_pose']:.0f} / {a['az_pose']:.0f} deg", f"{tilt(c1):.0f} / {c1['elev_pose']:.0f} / {c1['az_pose']:.0f} deg", f"{tilt(c2):.0f} / {c2['elev_pose']:.0f} / {c2['az_pose']:.0f} deg"],
        ["Pieces under 80% / 50% visible", f"{pc(k['lt80'])} / {pc(k['lt50'])}", f"{pc(b1['lt80'])} / {pc(b1['lt50'])}", f"{pc(a['lt80'])} / {pc(a['lt50'])}", f"{pc(c1['lt80'])} / {pc(c1['lt50'])}", f"{pc(c2['lt80'])} / {pc(c2['lt50'])}"],
        ["Head lost / base lost (under 50%)", f"{pc(k['head_lt50'])} / {pc(k['base_lt50'])}", f"{pc(b1['head_lt50'])} / {pc(b1['base_lt50'])}", f"{pc(a['head_lt50'])} / {pc(a['base_lt50'])}", f"{pc(c1['head_lt50'])} / {pc(c1['base_lt50'])}", f"{pc(c2['head_lt50'])} / {pc(c2['base_lt50'])}"],
        ["Pieces read right, unseen sets (current model, 95% CI)", acc(k), acc(b1), acc(a), acc(c1), acc(c2)],
        ["Pieces read right, seen styles", f"{k['acc_easy'][0]:.0f}%", f"{b1['acc_easy'][0]:.0f}%", f"{a['acc_easy'][0]:.0f}%", f"{c1['acc_easy'][0]:.0f}%", f"{c2['acc_easy'][0]:.0f}%"],
        ["Pixels per square at board centre (1280x720)", f"{k['px_per_sq_centre']:.0f}", f"{b1['px_per_sq_centre']:.0f}", f"{a['px_per_sq_centre']:.0f}", f"{c1['px_per_sq_centre']:.0f}", f"{c2['px_per_sq_centre']:.0f}"],
        ["Arm hides squares at READY / folded HOME (stock arm)", f"0% / {100 * k['arm']['HOME']['sq_hidden_gt50']:.0f}%", f"0% / {100 * b1['arm']['HOME']['sq_hidden_gt50']:.0f}%", f"0% / {100 * a['arm']['HOME']['sq_hidden_gt50']:.0f}%", f"0% / {100 * c1['arm']['HOME']['sq_hidden_gt50']:.0f}%", f"0% / {100 * c2['arm']['HOME']['sq_hidden_gt50']:.0f}%"],
        ["Lens to arm working volume, stock / extended arm (mm)", f"{k['arm']['lens_to_swept_mm']:.0f} / {GE['kripner']['arm']['lens_to_swept_mm']:.0f}", f"{b1['arm']['lens_to_swept_mm']:.0f} / {GE['B1_small_move_e47']['arm']['lens_to_swept_mm']:.0f}", f"{a['arm']['lens_to_swept_mm']:.0f} / {GE['A_corner225_e45']['arm']['lens_to_swept_mm']:.0f}", f"{c1['arm']['lens_to_swept_mm']:.0f} / {GE['C_corner135_e45']['arm']['lens_to_swept_mm']:.0f}", f"{c2['arm']['lens_to_swept_mm']:.0f} / {GE['C_far315_e45']['arm']['lens_to_swept_mm']:.0f}"],
        ["Board-corner shift vs today's policy image", "0 px", f"{shift(b1):.0f} px", f"{shift(a):.0f} px", "policy image unchanged", "policy image unchanged"],
        ["Mount", "official 32x32 UVC mount", "reprinted top part + longer rear/side reach", "new stand (lens 90 mm out, 77 mm lower)", "clamp + pole + boom, or gooseneck", "clamp + pole at the human's corner"],
        ["Cost", "-", "re-record demos / re-fine-tune", "re-record demos / re-fine-tune (larger change)", "one webcam + clamp; 2nd camera calibration", "same as C1, longer USB cable"],
        ["Main risk", "unseen-set accuracy 69%", "policy mismatch; more overlap", "largest policy mismatch", "boom 81 mm from the arm's volume", "human hands/body near the camera"],
    ]
    table_slide("01_options_A_B_C", "Options A / B / C compared (30.9 mm squares, 63 mm king, 300 real positions)", head, rows,
                "Options compared. Accuracy columns are read off the measured elevation curve for the current model (unseen sets = Fenit+ChessQ, seen = ChessReD+videos) at the elevation seen from the board centre, with 95% bootstrap CIs over photos; the curve already contains the real photos' occlusion. Occlusion columns are simulated. Arm columns use Kripner's SO-101 URDF poses; the extended arm (+50 mm links) is from branch arm-choice.",
                widths=[0.19, 0.13, 0.15, 0.15, 0.19, 0.19], size=8.5,
                foot="Positions: 300 real lichess positions (40% 26+ pieces). Occlusion = fraction of a piece's own silhouette covered by nearer pieces. 'Lost' = head (top 35%) or base band (bottom 18%) under 50% visible.")
    # ---- plot slides copy order
    order = [("02_topdown_plan_30mm", "fig_topdown_30.png", "Top-down plan for the 30.9 mm board. Grey/pink dots: where the stock and extended arm sweep while its tip works over the board (sampled poses, no IK). Stars/circles: lens positions; arrows: aim. The official mount puts today's camera 116 mm to the robot's right. C1 sits on the other side, 206 mm out; C2 is behind the human's far corner."),
             ("03_simulated_views", "fig_views_30.png", "Simulated views of one dense position from today's camera, B, A and C2. Green pieces are at least 80% visible, orange 50-80%, red under 50%. Dark grey is the arm at READY and the faint grey the folded HOME pose: the folded arm covers the left files in today's view."),
             ("04_occlusion_heatmap", "fig_heatmap.png", "Share of pieces under 80% visible (left) and pieces whose head or base is under 50% visible (right) over elevation (rows) and azimuth (columns), 300 real positions, lens distance fitted so the board plus king height fits with 4% margin. Corner azimuths (45/135/225/315) beat side-on ones between about 35 and 55 deg; the current camera (red line) already sits in the low-occlusion band."),
             ("05_occlusion_vs_accuracy", "fig_tradeoff.png", "The trade-off. Orange and blue: simulated occlusion falls steadily with elevation. Green: measured accuracy on unseen sets peaks at 35-50 deg and falls off above 55 deg (band = 95% CI); grey: seen styles stay flat at 97-99%. The current camera (red line) is just past the edge of the accuracy peak."),
             ("06_simulator_vs_real", "fig_sim_vs_real.png", "Does the simulator line up with reality? On 300 sampled held-out video frames (9,000 pieces), pieces the simulator marks under 50% visible are misread 10.3% of the time against 1.4% when at least 95% visible; hidden heads 14.6% vs 2.0%. Caveat: Fenit (unseen sets, 4,074 pieces) shows no such relation; there appearance, not occlusion, dominates the errors."),
             ("07_sensitivity_piece_height_and_distance", "fig_sensitivity.png", "Sensitivity. Left: king 50, 63 and 75 mm on the same 30.9 mm squares (all pieces scaled uniformly, so base width scales too). At 45 deg a corner view has 3.0, 5.5 and 22.9% of pieces under 80% visible: our unmeasured set could matter a lot if it is fat. Right: standing back from the closest fit slightly increases occlusion."),
             ("08_topdown_plan_50mm", "fig_topdown_50.png", "Same plan for 50 mm squares and a 95 mm king (board near edge kept 114 mm from the arm base). The stock arm's tip reaches 430 mm and cannot cover the far rank (board far edge at 514 mm); the extended arm's 526 mm just does. The same 45 deg corner views scale to lens height 495 mm and 333 mm sideways."),
             ("09_simulated_views_50mm", "fig_views_50.png", "Simulated views of one dense position for the 50 mm board, camera at 45 deg elevation: arm-side corners, far corner and side-on. Corner views keep about 4% of pieces under 80% visible against 8% side-on.")]
    for n, f, cap in order:
        shutil.copy(OUT / f, OUT / f"{n}.png")
        caption(n, cap)
    # ---- 10 big board table
    cc = [("A_corner225_e45", "A / C1-style corner, arm side"), ("C_corner135_e45", "C1 arm-side corner"), ("C_far315_e45", "C2 far corner"), ("S_side90_e45", "side-on (for comparison)")]
    rows = []
    for n, lab in cc:
        g, e = G5[n], G5E[n]
        rows.append([lab, f"{g['lens'][0]:.0f}, {g['lens'][1]:.0f}, {g['lens'][2]:.0f}", pc(g["lt80"]), pc(g["lost"]), f"{g['arm']['lens_to_swept_mm']:.0f} / {e['arm']['lens_to_swept_mm']:.0f}", f"{100 * g['arm']['HOME']['sq_hidden_gt50']:.0f}% / {100 * e['arm']['HOME']['sq_hidden_gt50']:.0f}%", f"{g['px_per_sq_centre']:.0f}"])
    table_slide("10_bigger_board_50mm", "Bigger board: 50 mm squares, 95 mm king (45 deg elevation placements)",
                ["Placement", "Lens (x, y, z) mm", "Under 80% visible", "Head/base lost", "Lens to arm volume, stock / extended (mm)", "HOME hides, stock / extended", "px per square"], rows,
                "Same 45 deg placements for a 50 mm board (95 mm king, ratio 1.9). Occlusion is a little lower than on Kripner's board because the king/square ratio is smaller (1.9 vs 2.04); corner views still halve the overlap of side-on views. Lens height scales with the board (495 mm). Board near edge fixed 114 mm from the arm base; the far rank is beyond the stock arm's tip reach (430 mm) and just inside the extended arm's (526 mm).",
                widths=[0.2, 0.15, 0.12, 0.12, 0.2, 0.13, 0.08], size=9,
                foot="Elevation keeps the same measured-accuracy argument (peak 40-50 deg); the model was trained on photos, not on board size.")
    # ---- 11 mount
    body = (
        "What the official SO-ARM100 parts allow (TheRobotStudio/SO-ARM100, Optional/):\n"
        "  - Overhead_Cam_Mount_32x32_UVC_Module: arm_base + cam_mount_bottom (231 mm) + middle (163 mm) + top (182 mm), screwed with M2. One FIXED pose\n"
        "    per print: no height, tilt or pan adjustment. Kripner's calibration (lens 116 mm to the robot's right, 31 mm forward, 392 mm up, 66 deg tilt) is this mount.\n"
        "  - Overhead_Cam_Mount_Webcam: arm_base + bottom + top (242 mm), no middle part. Tilt is adjustable at the webcam's own hinge; height is fixed\n"
        "    (my estimate from part lengths: roughly 100-160 mm lower than the UVC mount; measure the print). Designed for 640x480.\n"
        "  - Both stand beside the arm base; neither can reach a lens 206 mm out or behind the base.\n\n"
        "Reachable placements:\n"
        "  B (191, -55, 385): NOT with an official mount. Needs a reprinted cam_mount_top (lens 75 mm further right, 86 mm further back, tilt 52 deg instead of 66)\n"
        "     or a separate stand. Lowering the pole alone fails: at lens (116, 31, 265) the board no longer fits the 75 deg view.\n"
        "  C1 (-206, 32, 315) and C2 (206, 444, 315): separate hardware. A mirrored official webcam mount at (-116, 31, 265..300) was tested and REJECTED:\n"
        "     it sits only 23-34 mm from the arm's working volume.\n\n"
        "Mounting the first choice (C1, perception camera):\n"
        "  1. Camera: any USB camera with >= 77 deg horizontal FOV at 16:9 (>= 62 deg at 4:3). The simulator assumes Kripner's 74.9 deg rectified lens at 1280x720.\n"
        "  2. Clamp a pole to the table edge on the robot's LEFT (h-file side), with the lens 206 mm to the left of the arm-base axis, 32 mm in front of it\n"
        "    , 315 mm above the table; a horizontal boom or gooseneck puts the lens there.\n"
        "  3. Tilt 45 deg down and yaw so the optical axis hits the board centre (the centre of the d/e files, rank 4/5 line).\n"
        "  4. Check in the live view (1280x720): the board should be a diamond with corners near (640,167), (286,360), (640,718), (994,360), keep every\n"
        "     corner at least 2% inside the frame; +-15 mm and +-3 deg errors keep everything in frame about 80% of the time, so adjust with the live view.\n"
        "  5. Keep the lens 60 mm or more from the arm's reach; here it is 81 mm (stock) and 92 mm (extended). Calibrate it with calib_charuco.py like the others.")
    text_slide("11_mount_instructions", "Mounting: what the official parts allow and how to place the camera", body,
               "Mount feasibility and instructions. The official 32x32 UVC mount is one fixed pose (Kripner's); the webcam mount has a hinge for tilt. Neither reaches the recommended placements, so option C needs a clamp, pole and boom (or gooseneck) on the robot's left; option B needs a reprinted top part. Assumption flagged: our camera is taken to be the InnoMaker U20CAM with Kripner's lens (74.9 deg rectified, 1280x720); check the webcam's FOV if another model is used.", size=10)
    # ---- 12 validation
    v = json.load(open(R / "validate.json"))
    fig, ax = plt.subplots(figsize=(6.5, 6))
    for r in v:
        ax.scatter(r["vis_ref"], r["vis_mine"], s=18, label=f"elev {r['elev']}, az {r['az']}: mean |diff| {r['mean_abs_diff']:.3f}, max {r['max_abs_diff']:.3f}")
    ax.plot([0.3, 1], [0.3, 1], "k--", lw=1); ax.set_xlabel("brute-force z-buffer visible fraction"); ax.set_ylabel("mask-painter visible fraction")
    ax.legend(fontsize=7); ax.set_title("Renderer validation (per piece)"); fig.tight_layout(); fig.savefig(OUT / "12_renderer_validation.png"); plt.close(fig)
    caption("12_renderer_validation", "The fast occlusion method (exact projected silhouettes, painter order by distance) against an independent per-pixel triangle z-buffer on three scenes: mean absolute difference 0.000-0.005 in visible fraction, worst piece 0.05.")


if __name__ == "__main__":
    main()
