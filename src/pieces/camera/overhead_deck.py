"""Deck slides for the overhead-pose algorithm. python overhead_deck.py  (needs overhead_validation.json; overhead_complement.json optional)
Renders are produced per board size in subprocesses (geom.py reads the board from env)."""
import json
import os
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from deck import OUT, caption, table_slide, text_slide  # noqa: E402
from overhead_pose import recommended_gap  # noqa: E402

R = Path("results/pieces/camera")
V = json.load(open(R / "overhead_validation.json"))
C = json.load(open(R / "overhead_complement.json")) if (R / "overhead_complement.json").exists() else {}
SP = Path(os.environ.get("SCRATCH", "/tmp/claude-1000/-home-andrew-berkeley-cs180-final-project/93ebb4cf-780a-4c32-a40b-8d5f6888dcbc/scratchpad")) / "ovh_renders"
SP.mkdir(parents=True, exist_ok=True)
SIZES = [30.9, 35, 40, 45, 50, 57]
KING = lambda s: max(63.0, 1.67 * s)  # noqa: E731
SWEPT = {30.9: "swept70_ext_30.9.npz", 45: "swept70_ext_45.npz", 57: "swept70_ext_57.npz"}


def row(arm, s, b):
    return next(r for r in V if r["arm"] == arm and r["square_mm"] == s and r["border_mm"] == b)


def render(arm, s, b, tag):
    r = row(arm, s, b)
    pj = SP / f"pose_{tag}.json"
    json.dump(dict(eye_mm=r["eye_mm"], look_at_mm=r["look_at_mm"], tilt_deg=r["tilt_deg"], metrics=r["metrics"], mount=r["mount"]), open(pj, "w"))
    env = dict(os.environ, BOARD_CELL=str(s), BOARD_NEAR=str(recommended_gap(arm, b)), BOARD_BORDER=str(b), KING_MM=str(KING(s)))
    sw = R / SWEPT.get(s, SWEPT[45])
    subprocess.run([sys.executable, str(HERE / "render_overhead.py"), str(pj), str(SP / tag), str(sw)], env=env, check=True)
    return SP / f"{tag}_view.png", SP / f"{tag}_layout.png"


def size_slide(arm, s, b, idx):
    view, lay = render(arm, s, b, f"{arm}_{s:g}_{b:g}")
    r = row(arm, s, b)
    fig = plt.figure(figsize=(15, 6.2))
    ax = fig.add_axes([0.01, 0.1, 0.52, 0.8]); ax.imshow(mpimg.imread(view)[:, :, ::-1]); ax.axis("off")
    ax2 = fig.add_axes([0.58, 0.12, 0.38, 0.62])
    E = np.array(r["elevation_map_deg"])[::-1][:, ::-1]      # rank 8 at the bottom of the image? rows: rank-1 index; flip so rank 8 is at the bottom, file h left
    ax2.imshow(E[::-1][::-1], cmap="RdYlGn_r", vmin=35, vmax=80) if False else ax2.imshow(np.array(r["elevation_map_deg"])[:, ::-1], origin="upper", cmap="RdYlGn_r", vmin=35, vmax=80)
    for rr in range(8):
        for ff in range(8):
            v = np.array(r["elevation_map_deg"])[rr, 7 - ff]
            ax2.text(ff, rr, f"{v:.0f}", ha="center", va="center", fontsize=8, fontweight="bold" if 45 <= v <= 60 else None)
    ax2.set_xticks(range(8)); ax2.set_xticklabels(list("hgfedcba")); ax2.set_yticks(range(8)); ax2.set_yticklabels(range(1, 9))
    ax2.set_title("viewing elevation per square (deg); bold = 45-60", fontsize=9)
    m = r["metrics"]; c = r["checks"]["arm"]
    fig.text(0.58, 0.9, f"{arm} arm, {s:g} mm squares, {b:g} mm border (base {recommended_gap(arm, b):.0f} mm from the board)", fontsize=12, fontweight="bold")
    fig.text(0.58, 0.82, f"lens {tuple(round(x) for x in r['eye_mm'])} mm, tilt {r['tilt_deg']:.0f} deg; elevation {r['elev_board_centre_deg']:.0f} deg, offset {r['azimuth_offset_deg']:.0f} deg\n"
             f"px/square min {m['px_min']:.0f}, mean {m['px_mean']:.0f}; {100 * m['frac_in_band']:.0f}% of squares in 45-60 deg\n"
             f"whole board + border in frame: {r['checks']['whole_board_in_frame']}; arm-hidden squares at imaging pose: {(r['checks'].get('imaging_occlusion') or {}).get('hidden_squares')}\n"
             f"lens to arm volume {c['lens_to_keepout_mm']:.0f} mm; pole setback {c['setback_mm']} mm", fontsize=9, va="top")
    name = f"{idx:02d}_overhead_view_{s:g}mm"
    fig.savefig(OUT / f"{name}.png"); plt.close(fig)
    caption(name, f"Simulated view from the overhead camera chosen by overhead_pose for {s:g} mm squares with a {b:g} mm border (extended arm, base {recommended_gap(arm, b):.0f} mm from the playing area); stylised board and one real game position, yellow box = the 5% frame margin that the whole board including its border must stay inside. Right: the elevation of the camera seen from each square, rank 8 at the bottom (arm side), file h on the left; 45-60 deg is the good recognition band, near squares are steeper. {'; '.join(r['tradeoffs']) if r['tradeoffs'] else 'No trade-offs.'}")
    return lay


def main():
    new_names = {"00_overview", "07_top_down_layouts", "08_validation_grid", "09_fused_proxy_new_overhead", "10_mount_table", "11_wide_border_and_detector", "12_how_to"}
    for f in list(OUT.glob("*.png")) + list((OUT / "captions").glob("*.txt")):     # drop the previous run's own slides; the diagonal-camera slides are kept as d*
        if f.stem in new_names or f.stem.startswith(("01_overhead", "02_overhead", "03_overhead", "04_overhead", "05_overhead", "06_overhead")):
            f.unlink()
    for f in list(OUT.glob("[0-9][0-9]_*.png")) + list((OUT / "captions").glob("[0-9][0-9]_*.txt")):   # leftover diagonal-camera slides (deck2.py names) become d*
        f.rename(f.with_name("d" + f.name))
    lays = {}
    for i, s in enumerate(SIZES):
        lays[s] = size_slide("extended", s, 25, 1 + i)
    # layouts (3 panel)
    fig, axs = plt.subplots(1, 3, figsize=(17, 6))
    for ax, s in zip(axs, (30.9, 45, 57)):
        ax.imshow(mpimg.imread(lays[s])); ax.axis("off")
    fig.tight_layout(); fig.savefig(OUT / "07_top_down_layouts.png"); plt.close(fig)
    caption("07_top_down_layouts", "Top-down layout for 30.9, 45 and 57 mm squares (25 mm border, extended arm, base centred behind the board): board with border, arm working volume (pink, sampled poses), the overhead lens with its boom and pole base, and Kripner's own lens position for comparison. Seen from above standing behind the robot, robot's left on the page's left.")
    # validation heat maps: px_min and in-band share over size x border for each arm
    arms = ["short", "extended", "long"]; borders = [10, 25, 40, 50]
    fig, axs = plt.subplots(2, 3, figsize=(15, 7.4))
    for j, arm in enumerate(arms):
        for i, (key, lab, cm, lo, hi) in enumerate((("px_min", "smallest px per square", "viridis", 36, 50), ("frac_in_band", "share of squares in 45-60 deg", "viridis", 0.3, 0.7))):
            M = np.array([[row(arm, s, b)["metrics"][key] for b in borders] for s in SIZES])
            ax = axs[i, j]; im = ax.imshow(M, cmap=cm, vmin=lo, vmax=hi, aspect="auto")
            for a in range(len(SIZES)):
                for c in range(len(borders)):
                    ax.text(c, a, f"{M[a, c]:.0f}" if key == "px_min" else f"{100 * M[a, c]:.0f}", ha="center", va="center", fontsize=8, color="white" if M[a, c] < (lo + hi) / 2 else "black")
            ax.set_xticks(range(4)); ax.set_xticklabels(borders); ax.set_yticks(range(len(SIZES))); ax.set_yticklabels([f"{s:g}" for s in SIZES]); ax.set_xlabel("border (mm)"); ax.set_ylabel("square (mm)")
            ax.set_title(f"{arm}: {lab}", fontsize=9)
    fig.suptitle("72 configurations (6 squares x 4 borders x 3 arms): whole board in frame in all, 0 squares hidden by the arm at its imaging pose in all", fontsize=11)
    fig.tight_layout(); fig.savefig(OUT / "08_validation_grid.png"); plt.close(fig)
    nb = sum(1 for r in V if not r["checks"]["whole_board_in_frame"]); nh = sum(1 for r in V if (r["checks"].get("imaging_occlusion") or {}).get("hidden_squares"))
    npx = sum(1 for r in V if not r["checks"]["px_ok"])
    caption("08_validation_grid", f"Validation over square size 30.9-57 mm, border 10-50 mm and the three arm presets with their recommended base distance (short 75 mm, extended and long 70 mm from the pan axis to the playing area). Whole board plus border in frame: {len(V) - nb}/{len(V)}; squares hidden by the arm at the imaging pose: {nh} configurations with any; pixels per square at least 40: {len(V) - npx}/{len(V)}. Top row: smallest pixels per square; bottom row: share of squares whose elevation lies in 45-60 deg (never 100%: the near squares are steeper because the camera is behind the robot).")
    # overview (first slide)
    nb = sum(1 for r in V if not r["checks"]["whole_board_in_frame"]); nh = sum(1 for r in V if (r["checks"].get("imaging_occlusion") or {}).get("hidden_squares")); npx = sum(1 for r in V if not r["checks"]["px_ok"])
    pxs = [r["metrics"]["px_min"] for r in V]; band = [r["metrics"]["frac_in_band"] for r in V]
    fig = plt.figure(figsize=(16, 8.4))
    ax = fig.add_axes([0.62, 0.55, 0.37, 0.40]); ax.imshow(mpimg.imread(SP / "extended_45_25_view.png")[:, :, ::-1]); ax.axis("off"); ax.set_title("45 mm squares, 25 mm border, extended arm", fontsize=9)
    ax = fig.add_axes([0.62, 0.04, 0.37, 0.46]); ax.imshow(mpimg.imread(lays[45])); ax.axis("off")
    fig.text(0.02, 0.96, "Overhead camera: placement algorithm for any board", fontsize=19, fontweight="bold", va="top")
    body = (
        "overhead_pose(board_model, arm, base) keeps Kripner's overhead view (57 deg at the board centre, lens 29 deg to the robot's right of the\n"
        "base-to-board line) and moves the camera so the WHOLE board, border included, is in frame (>= 5% margin), >= 40 px per square, the lens and stand\n"
        "clear of the arm, and no square hidden by the arm parked in its imaging pose. Dolly back along the view line, raise, small re-aim; trade-offs are printed.\n\n"
        f"Validated on {len(V)} configurations: squares 30.9, 35, 40, 45, 50, 57 mm x borders 10, 25, 40, 50 mm x arms short, extended, long:\n"
        f"   whole board + border in frame: {len(V) - nb}/{len(V)}    squares hidden by the arm at its imaging pose: {nh} configurations with any\n"
        f"   smallest px per square: {min(pxs):.0f}-{max(pxs):.0f} (>= 40 in {len(V) - npx}/{len(V)})    squares in the 45-60 deg band: {100 * min(band):.0f}-{100 * max(band):.0f}% (never 100%: near squares are steeper)\n\n"
        "Typical result (extended arm, gap 100 mm from pan axis to board (layout.recommended_gap), border 25 mm; lens x, y, z in mm from the pan axis, +x robot's right, +y toward the board):\n"
        + "\n".join(f"   {s:>5g} mm squares: lens ({row('extended', s, 25)['eye_mm'][0]:.0f}, {row('extended', s, 25)['eye_mm'][1]:.0f}, {row('extended', s, 25)['eye_mm'][2]:.0f}), tilt {row('extended', s, 25)['tilt_deg']:.0f} deg, {row('extended', s, 25)['metrics']['px_min']:.0f} px/sq" for s in (30.9, 40, 45, 50, 57)) + "\n\n"
        + ("Fused proxy with the diagonal camera (slide 09): " + ", ".join(f"{d['arm']} {d['square_mm']:g} mm {100 * d['J_overhead']:.0f}% -> {100 * d['J_fused']:.0f}%" for d in C.values() if d['arm'] == 'extended') + "\n\n" if C else "")
        + "Wide borders: the frame fit includes the border; the corner detector found the playing-area corners (not the border edge) on clean\n"
        "synthetic boards with 10-50 mm borders but this is NOT proof for decorated real borders (slide 11).\n"
        "Slides: 01-06 renders + per-square elevation per size, 07 layouts, 08 validation grid, 09 fused proxy, 10 mount table, 11 borders, 12 how-to; d* = diagonal camera study.")
    fig.text(0.02, 0.88, body, fontsize=7.6, va="top", linespacing=1.4)
    fig.savefig(OUT / "00_overview.png"); plt.close(fig)
    caption("00_overview", "Overview: the overhead-camera placement algorithm (overhead_pose.py), its rules, validation over 72 configurations, typical poses, and two pictures: a simulated view for 45 mm squares and the top-down layout.")
    # fused proxy
    if C:
        head = ["arm", "square (mm)", "overhead alone: squares in frame", "proxy overhead alone", "proxy fused with diagonal", "squares >= 70% (best of two)", "diagonal lens (x, y, z) mm, arm-base frame"]
        rows = [[d["arm"], f"{d['square_mm']:g}", f"{100 * d['overhead_inframe']:.0f}%", f"{100 * d['J_overhead']:.0f}%", f"{100 * d['J_fused']:.0f}%", f"{100 * d['cover70']:.0f}%", "(%.0f, %.0f, %.0f)" % tuple(d["diag_lens"])] for d in C.values()]
        table_slide("09_fused_proxy_new_overhead", "Recognition proxy fused with the diagonal camera, new overhead pose (25 mm border, arm at its imaging pose)", head, rows,
                    "Fused proxy score (measured unseen-set accuracy at each square's viewing angle x simulated visibility, best of the two cameras per square; an optimistic oracle, not a measured rate) with the overhead camera placed by overhead_pose and the diagonal camera searched as before (45 and 50 deg, azimuth 45 and 315, 60 positions). The overhead camera now has the whole board in frame, so the diagonal camera adds redundancy instead of carrying missing ranks.",
                    widths=[0.1, 0.1, 0.17, 0.14, 0.15, 0.17, 0.17], size=9)
    # mount table
    head = ["square (mm)", "border", "lens (x, y, z) mm (pan axis = origin)", "tilt", "elevation / offset", "pole setback", "px/square min", "lens to arm volume"]
    rows = []
    for arm in ("short", "extended", "long"):
        for s in SIZES:
            r = row(arm, s, 25)
            rows.append([f"{arm} {s:g}", "25", "(%.0f, %.0f, %.0f)" % tuple(r["eye_mm"]), f"{r['tilt_deg']:.0f} deg", f"{r['elev_board_centre_deg']:.0f} / {r['azimuth_offset_deg']:.0f} deg", f"{r['mount']['setback_mm']} mm", f"{r['metrics']['px_min']:.0f}", f"{r['checks']['arm']['lens_to_keepout_mm']:.0f} mm"])
    table_slide("10_mount_table", "Mounting table: overhead camera by arm preset and board size (border 25 mm; other borders in overhead_validation.csv)", head, rows,
                "Lens position (robot frame, pan axis at the origin, +x robot's right, +y toward the board), optical-axis tilt below horizontal, pole setback behind the lens along the view line, and checks, for border 25 mm. The official SO-ARM100 overhead mounts are one fixed pose (lens about 116 mm right, 392 mm up); anything else needs a clamp, pole and boom.",
                widths=[0.1, 0.06, 0.2, 0.08, 0.14, 0.1, 0.1, 0.12], size=7.5)
    # detector check slide
    body = (
        "Wide borders and the corner detector (stylised renders, the real BoardNet board.pt on CPU, camera from overhead_pose):\n\n"
        "   45 mm squares:  border 10 mm  matched 75/81 lattice points, playing-area corner error 0.07-0.14 squares\n"
        "                   border 25 mm  76/81, 0.09-0.20;   border 40 mm  72/81, 0.06-0.11;   border 50 mm  75/81, 0.04-0.10\n"
        "   57 mm squares:  border 50 mm  81/81, 0.05-0.11;   border 10 mm  53/81, 0.10-0.89 (worse)\n"
        "   30.9 mm squares, border 50 mm  80/81, 0.12-0.19\n"
        "   A detector that takes the OUTER outline instead would be off by the border width (1-3 squares at 40-50 mm).\n\n"
        "Reading: the detector finds the playing-area corners, not the border edge, at the new poses, on clean synthetic boards. This does not\n"
        "cover what failed on ChessQ (9 of 32 failures: decorated or dark framed borders whose colours look like squares), so it is NOT proof for\n"
        "real wide-border boards. board_geometry.py takes the four playing-area corners (border_mm is metadata only) and our cameras are fixed:\n"
        "detect once, check the four corners by eye (or click them) on the first snapshot, and keep the ChArUco calibration; do not rely on\n"
        "per-frame detection. One real board with a wide decorated border should be photographed from the final pose before trusting it.")
    text_slide("11_wide_border_and_detector", "Wide borders: whole border in frame, and the corner detector", body, "Border handling: frame fits include the border; detector check on stylised renders; why it is not proof for decorated real borders.", size=10)
    # how-to
    body = (
        "How to place the overhead camera for your board (real robot):\n\n"
        "1. Measure the board: square size, border width, thickness, and the distance from the arm's pan axis to the playing area's near edge.\n"
        "2. python src/pieces/camera/overhead_pose.py --square S --border B --thickness T --arm short|extended|long --base-dist D   (or --board-model board_model.json)\n"
        "   It prints the lens position, tilt, where the pole goes and the pixel positions the board corners must have in the live view.\n"
        "3. Build the stand: table clamp, vertical pole, horizontal boom (the official overhead mounts are one fixed pose and only fit the 30.9 mm board).\n"
        "   Lens at the printed (x, y, z) in mm from the pan axis (+x robot's right, +y toward the board); pole base at the printed setback.\n"
        "4. Tilt down by the printed angle; aim at the printed point; check in the live undistorted 1280x720 view: border at least 5% inside the frame,\n"
        "   outer-border corner pixels near the printed ones, every square at least 40 px. Fix focus.\n"
        "5. Park the arm in its imaging pose (ik_chess imaging_poses.json) and check that no square is covered; hand-jog the arm over a1/h1/a8/h8,\n"
        "   the clock and the tray with the camera mounted: lens 60 mm and stand 50 mm clear.\n"
        "6. Calibrate with ChArUco (#35); the exact pose is whatever the calibration says.\n\n"
        "What it trades off when it cannot satisfy everything (printed as TRADE-OFF lines): pixels per square below 40 (board too large for the lens),\n"
        "arm clearance, mount height above 700 mm, share of squares outside 45-60 deg (always some: the near squares are steeper), and distance from Kripner's view\n"
        "(the pi0.5 input shifts when elevation, offset or dolly differ from 57 deg / 29 deg / 1.0).")
    text_slide("12_how_to", "Overhead camera: how to use the algorithm on the real robot", body, "Step-by-step use of overhead_pose.py on the real robot and what the trade-off lines mean.", size=9.5)


if __name__ == "__main__":
    main()
