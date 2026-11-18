#!/usr/bin/env python3
"""Figures and the feh deck for docs/LEADER_STOCK.md -> results/leader_stock/feh/NN_name.png + captions/NN_name.txt.   python plots.py   (reads results/leader_stock/*.json|npz)"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402

R = common.REPO / "results" / "leader_stock"
F = R / "feh"; C = F / "captions"
LEAD, FOL, GREY, RED = "#d95f02", "#1b6ca8", "#6b6b6b", "#b2182b"
plt.rcParams.update({"font.size": 15, "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 17, "figure.dpi": 100, "savefig.dpi": 100})
CASES = ["e7e5", "a8a6"]
JN = ["pan", "lift", "elbow", "wrist flex", "wrist roll"]


def J(n):
    return json.load(open(R / n))


def save(fig, name, cap):
    F.mkdir(parents=True, exist_ok=True); C.mkdir(exist_ok=True)
    fig.savefig(F / f"{name}.png", bbox_inches="tight", facecolor="white"); plt.close(fig)
    (C / f"{name}.txt").write_text(cap.strip() + "\n")


def top(P):          # arm frame (x forward, y left) -> screen (right, up): the robot at the bottom looking away
    return -P[:, 1] * 1000, P[:, 0] * 1000


def fig_overview():
    b, ra = J("board_mapping.json"), J("real_replay.json")
    o = {c: J(f"ops_{c}.json") for c in CASES}
    fig = plt.figure(figsize=(16, 9))
    fig.text(0.04, 0.92, "The leader stays STOCK; only the follower is long", fontsize=30, weight="bold")
    fig.text(0.04, 0.865, "LeRobot teleop copies leader joint ANGLES to the follower, so link lengths never enter.", fontsize=18, color=GREY)
    img = plt.imread(common.REPO / "src/robot/arms/media/render_stock_vs_long_ready.png")
    ax = fig.add_axes([0.5, 0.08, 0.47, 0.72]); ax.imshow(img); ax.axis("off"); ax.set_title("stock (leader) vs long (follower)", fontsize=16)
    k = b["pawn"]
    lines = [
        ("Evidence", "7 published systems drive a larger follower from a smaller or scaled leader in joint space (ALOHA, ALOHA 2, AirExo 80 %, GELLO, FACTR, PAPRLE ...)"),
        ("Sim", f"e7e5 and a8a6 on the 57 mm board: the long follower copies the stock leader's angles; placement error {J('replay_e7e5_nominal.json')['err_mm']:.1f} / {J('replay_a8a6_nominal.json')['err_mm']:.1f} mm"),
        ("Scale", f"same angles, follower TCP {k['radial_scale_follower_over_leader']['mean']:.1f}x the leader's reach (range {k['radial_scale_follower_over_leader']['min']:.1f}-{k['radial_scale_follower_over_leader']['max']:.1f}x over the board)"),
        ("Resolution", f"1 encoder tick = up to {k['follower_mm_per_tick']['worst_joint_max']:.2f} mm at the follower TCP (57 mm squares)"),
        ("Soft limit", f"{ra['frac_frames_lift_below_soft_limit'] * 100:.1f} % of real stock-teleop frames command shoulder_lift < -57 deg"),
        ("Must do", "calibrate leader and follower with MATCHED range midpoints (a naive long-follower calibration shifts shoulder_lift by about 22 deg)"),
    ]
    y = 0.78
    for h, t in lines:
        fig.text(0.04, y, h, fontsize=17, weight="bold", color=FOL); y -= 0.035
        import textwrap
        for ln in textwrap.wrap(t, 52):
            fig.text(0.04, y, ln, fontsize=14); y -= 0.03
        y -= 0.02
    save(fig, "00_overview", "Overview: the leader stays stock. Slides: 01 literature, 02 joint angles identical, 03 TCP paths and scale, 04 board mapping, 05 resolution, 06 soft limit, 07 hand effort, 08 real SO-101 data on the long arm, 09 calibration pitfall, 10-11 video frames, 12 real-data replay. Videos: leader_stock_side_by_side.mp4, real_replay_stock_vs_long.mp4. Doc: docs/LEADER_STOCK.md.")


def fig_lit():
    rows = [
        ("ALOHA\nZhao et al., RSS 2023\narXiv 2304.13705", '"we use direct joint-space mapping from a smaller robot, WidowX"', "leader WidowX 250 (~650 mm reach, Trossen page)\nfollower ViperX 300 (750 mm, paper Fig. 3)"),
        ("ALOHA 2\nALOHA 2 Team, 2024\narXiv 2405.02292", '"2 smaller WidowX arms (Trossen Robotics, b) (the "leader")"; "The follower joints are synchronized with the leader arms"', "'smaller', no numbers"),
        ("AirExo\nFang et al., 2023\narXiv 2309.14975", '"we dimension AirExo to be 80% of the robot\'s size"; "precise joint-level teleoperations"', "leader = 80 % of the robot's size"),
        ("GELLO\nWu et al., 2023\narXiv 2309.13037", '"a small-scale version of the target arm"; joint positions "directly sent as a joint command"', "scaled replica (UR5, Franka, xArm), ratio not stated"),
        ("FACTR\nLiu et al., 2025\narXiv 2502.17432", '"scaled-down but kinematically equivalent version of the follower arms"; leader joints "mirrored" in joint space', "scaled down, ratio not stated"),
        ("PAPRLE\nKwon et al., 2025\narXiv 2507.05555", 'puppeteers "scaled replicas of different arms"; follower "directly tracks the commanded joint positions"', "scaled replicas, ratio not stated"),
        ("Sujit et al., 2025\narXiv 2507.13602", 'leader\'s DH parameters "a scaled version of the follower\'s"', "scaled; Jacobian scales, angles do not"),
    ]
    fig, ax = plt.subplots(figsize=(16, 9)); ax.axis("off")
    ax.set_title("Published leaders that differ in size from the follower and drive it in joint space", fontsize=20, loc="left", weight="bold")
    xs = [0.0, 0.2, 0.66]
    for x, h in zip(xs, ["system", "what the paper says (verbatim)", "size difference"]):
        ax.text(x, 0.93, h, fontsize=15, weight="bold", color=FOL, transform=ax.transAxes)
    import textwrap
    y = 0.88
    for a, b_, c in rows:
        ax.text(xs[0], y, a, fontsize=11.5, va="top", transform=ax.transAxes, weight="bold")
        ax.text(xs[1], y, "\n".join(textwrap.wrap(b_, 58)), fontsize=11.5, va="top", transform=ax.transAxes)
        ax.text(xs[2], y, "\n".join(textwrap.wrap(c, 40)), fontsize=11.5, va="top", transform=ax.transAxes)
        ax.plot([0, 1], [y + 0.012] * 2, color="#cccccc", lw=0.8, transform=ax.transAxes)
        y -= 0.125
    save(fig, "01_literature", "Seven verified examples (quotes checked verbatim against the arXiv PDFs; full citations in docs/LEADER_STOCK.md). Only ALOHA and AirExo give numbers. Not found: an SO-100/SO-101 leader driving a different follower, so our pairing is new in the LeRobot community.")


def fig_angles():
    fig, axes = plt.subplots(2, 2, figsize=(16, 9), gridspec_kw=dict(height_ratios=[3, 1.2]), sharex="col")
    cols = plt.cm.tab10(np.arange(5))
    for j, c in enumerate(CASES):
        o = np.load(R / f"ops_{c}.npz"); t = o["t"]
        for i in range(5):
            axes[0, j].plot(t, np.degrees(o["ql"][:, i]), color=cols[i], lw=3, label=JN[i] + " (leader)" if j == 0 else None)
            axes[0, j].plot(t, np.degrees(o["qa"][:, i]), color="k", lw=1.2, ls="--", label="follower (measured)" if (i == 0 and j == 0) else None)
        axes[0, j].set_title(f"{c}: leader (colour) vs long follower (dashed black)"); axes[0, j].set_ylabel("joint angle (deg)")
        d = np.degrees(np.abs(o["qa"][:, :5] - o["ql"][:, :5]))
        axes[1, j].plot(t, d.max(1), color=RED); axes[1, j].set_ylabel("max |leader - follower| (deg)"); axes[1, j].set_xlabel("time (s)")
        ops = J(f"ops_{c}.json")
        axes[1, j].text(0.02, 0.8, f"command diff max {max(ops['leader_to_follower_cmd_max_abs_deg'][:5]):.2f} deg (quantisation); servo lag p95 {max(ops['follower_servo_tracking_p95_deg']):.2f} deg", transform=axes[1, j].transAxes, fontsize=12)
    axes[0, 0].legend(fontsize=11, ncol=2, loc="lower left")
    save(fig, "02_joint_angles", "Leader and follower joint angles are the same curves. The command difference is the 12-bit quantisation only (<0.1 deg); the dashed follower trace lags the command by the servo's response (at most 1.6 deg, 0.6 deg p95), the same lag any SO-101 follower has.")


def fig_tcp():
    fig, ax = plt.subplots(1, 3, figsize=(16, 7.5), gridspec_kw=dict(width_ratios=[1.1, 1.1, 1.1]))
    for j, c in enumerate(CASES):
        o = np.load(R / f"ops_{c}.npz")
        xl, yl = top(o["Pl"]); xf, yf = top(o["Pf"])
        ax[j].plot(xf, yf, color=FOL, lw=2.5, label="long follower TCP"); ax[j].plot(xl, yl, color=LEAD, lw=2.5, label="stock leader TCP")
        ax[j].plot(0, 0, "k^", ms=10); ax[j].set_aspect("equal"); ax[j].set_title(f"{c}, top view, pan axis at the origin"); ax[j].set_xlabel("lateral (mm)")
        ax[j].set_ylabel("forward (mm)" if j == 0 else "")
        s = J(f"ops_{c}.json")["radial_scale_follower_over_leader"]
        ax[j].text(0.97, 0.03, ha="right", s=f"reach ratio median {s['median']:.2f}\n(p5 {s['p5']:.2f}, p95 {s['p95']:.2f})", transform=ax[j].transAxes, fontsize=13)
    ax[0].legend(fontsize=12, loc="upper left")
    for c, col in zip(CASES, ("#444", "#999")):
        o = np.load(R / f"ops_{c}.npz"); rl = np.linalg.norm(o["Pl"][:, :2], axis=1); rf = np.linalg.norm(o["Pf"][:, :2], axis=1)
        m = rl > 0.06; ax[2].plot(o["t"][m], (rf / np.maximum(rl, 1e-3))[m], color=col, lw=2, label=c)
    ax[2].set_title("follower reach / leader reach"); ax[2].set_xlabel("time (s)"); ax[2].set_ylim(0, 2.6); ax[2].legend(fontsize=12)
    save(fig, "03_tcp_paths", "Same angles, different hand paths: the follower's tool tip covers about 1.5-2.1 times the leader's radial distance (not a constant: the wrist-to-tip segment is not lengthened). The operator watches the follower's gripper, not the leader's hand.")


def fig_board():
    d = np.load(R / "board_mapping.npz"); b = J("board_mapping.json")
    fig, ax = plt.subplots(1, 2, figsize=(16, 8))
    for k, (key, ttl, col) in enumerate((("pawn_Pl", "LONG follower grasp points (57 mm board)", FOL), ("pawn_Ps", "STOCK leader TCP at the same joint angles", LEAD))):
        P = d[key]; x, y = top(P); g = lambda f, r: f * 8 + r
        for f in range(8):
            ax[k].plot(x[[g(f, r) for r in range(8)]], y[[g(f, r) for r in range(8)]], color=col, lw=1.5)
        for r in range(8):
            ax[k].plot(x[[g(f, r) for f in range(8)]], y[[g(f, r) for f in range(8)]], color=col, lw=1.5)
        for nm in ("a1", "h1", "a8", "h8"):
            i = list(d["names"]).index(nm); ax[k].text(x[i], y[i], nm, fontsize=13, weight="bold", ha="center", va="center", bbox=dict(fc="white", ec="none", pad=1))
        ax[k].plot(0, 0, "k^", ms=10); ax[k].set_aspect("equal"); ax[k].set_title(ttl); ax[k].set_xlabel("lateral (mm)"); ax[k].set_xlim(-260, 260); ax[k].set_ylim(-20, 580)
    k = b["pawn"]
    ax[1].text(0.03, 0.03, f"best uniform scale fits to {k['similarity_fit_rms_mm_follower']:.0f} mm rms ({k['similarity_fit_max_mm_follower']:.0f} mm max)\nin follower units; leader TCP height {k['leader_tcp_height_mm']['min']:.0f} to {k['leader_tcp_height_mm']['max']:.0f} mm", transform=ax[1].transAxes, fontsize=13)
    save(fig, "04_board_mapping", "Where the 64 squares sit in each arm's workspace (same angles, same mm scale). The leader's map is a squashed, non-uniform copy of the board (reach ratio 1.4-2.0x); it is not meant to look like the board. The model's tool-centre point on the leader goes up to 16 mm below the plane of its base at near squares: check that the real leader's handle clears the desk there.")


def fig_resolution():
    d = np.load(R / "board_mapping.npz"); b = J("board_mapping.json")
    fig, ax = plt.subplots(1, 2, figsize=(16, 7))
    names = ["pan", "lift", "elbow", "wrist flex"]; k = b["pawn"]["follower_mm_per_tick"]
    lo = [k[n][0] for n in ("pan", "lift", "elbow", "wrist")]; hi = [k[n][1] for n in ("pan", "lift", "elbow", "wrist")]
    x = np.arange(4)
    ax[0].bar(x, hi, color=FOL, label="max over the 64 squares"); ax[0].bar(x, lo, color="#9ec5e3", label="min over the 64 squares")
    ax[0].set_xticks(x); ax[0].set_xticklabels(names); ax[0].set_ylabel("follower TCP mm per leader encoder tick (0.088 deg)")
    ax[0].set_title("one tick of one joint"); ax[0].legend(fontsize=12)
    ax[0].axhline(b["pawn"]["stock_arm_mm_per_tick_worst"], color=GREY, ls="--"); ax[0].text(3.4, b["pawn"]["stock_arm_mm_per_tick_worst"] + 0.01, "stock arm, worst", ha="right", color=GREY, fontsize=12)
    ax[1].axis("off")
    txt = [f"worst joint: {k['worst_joint_max']:.2f} mm per tick (stock arm: {b['pawn']['stock_arm_mm_per_tick_worst']:.2f})",
           f"a 57 mm square = {57 / k['worst_joint_max']:.0f}+ ticks of the worst joint", "",
           f"+-0.5 deg backlash (SO-101 spec) = up to {b['pawn']['backlash_0p5deg_tcp_mm_follower_worst']:.1f} mm at the long TCP",
           "(follower-side effect, independent of the leader choice)", "",
           "leader encoder quantisation is +-0.5 tick = +-0.044 deg, the same as for any SO-101 leader"]
    ax[1].text(0, 0.9, "\n".join(txt), fontsize=16, va="top")
    save(fig, "05_resolution", "Encoder resolution: one 12-bit tick (0.088 deg) of the leader moves the long follower's tool tip by at most 0.86 mm (stock arm 0.43 mm). Resolution is not the limit on 57 mm squares; follower backlash is, as already budgeted in the arm choice.")


def fig_soft():
    r = np.load(R / "real_replay.npz"); ra = J("real_replay.json")
    lift = np.degrees(r["q_leader"][:, 1])
    fig, ax = plt.subplots(1, 2, figsize=(16, 7), gridspec_kw=dict(width_ratios=[1.5, 1]))
    ax[0].hist(lift, bins=120, color=LEAD); ax[0].axvline(np.degrees(common.LIFT_SOFT_LIMIT_RAD), color=RED, lw=3)
    ax[0].set_xlabel("leader shoulder_lift command in 61 547 real stock-teleop frames (model deg)"); ax[0].set_ylabel("frames")
    ax[0].text(np.degrees(common.LIFT_SOFT_LIMIT_RAD) - 2, ax[0].get_ylim()[1] * 0.55, "long follower soft\nlimit -57 deg: commands\nto the left are clipped", color=RED, ha="right", fontsize=13)
    ax[0].set_xlim(-130, 70)
    ax[0].set_title("how often the follower would clip a real operator")
    ops = {c: J(f"ops_{c}.json") for c in CASES}
    ax[1].axis("off")
    t = [f"Kripner's 261 real episodes (stock leader):", f"  {ra['frac_frames_lift_below_soft_limit'] * 100:.1f} % of frames below -57 deg", f"  {ra['frac_episodes_with_any_clip'] * 100:.0f} % of episodes touch it", f"  deepest command {ra['lift_deg_min']:.0f} deg", "",
         "Our long-arm plans on the 57 mm board:"] + [f"  {c}: min lift {o['lift_deg_min']:.1f} deg (margin {o['lift_margin_to_soft_limit_deg']:.1f} deg)" for c, o in ops.items()] + ["", "Operator: do not pull the leader's shoulder back past", "-57 deg; nothing on the board needs it. The follower", "holds at its stop (the servo position limit set by", "range_min) and tracks again once the leader is back."]
    ax[1].text(0, 0.95, "\n".join(t), fontsize=15, va="top")
    save(fig, "06_soft_limit", "Soft limit: the long follower's shoulder_lift cannot go below -57 deg (spring post). A stock-arm operator reaches that in 2 % of real frames (18 % of episodes); our planned board moves stay far from it (deepest -29 deg, a vertical grasp on any square needs -47 deg at most). The follower clips, the leader does not: if the follower stops following, watch the follower and bring the leader's shoulder forward.")


def fig_effort():
    o = {c: np.load(R / f"ops_{c}.npz") for c in CASES}; j = {c: J(f"ops_{c}.json") for c in CASES}
    fig, ax = plt.subplots(1, 2, figsize=(16, 7), gridspec_kw=dict(width_ratios=[1.6, 1]))
    c = "a8a6"
    ax[0].plot(o[c]["t"], o[c]["F_s"], color=LEAD, lw=3, label="stock leader (the decision)"); ax[0].plot(o[c]["t"], o[c]["F_l"], color=GREY, lw=2, ls="--", label="a lengthened leader (rejected)")
    ax[0].set_xlabel("time (s)"); ax[0].set_ylabel("hand force at the handle to hold the pose (N)"); ax[0].set_title(f"{c}: holding the leader against gravity, no spring"); ax[0].legend(fontsize=13)
    ax[1].axis("off")
    t = ["Static gravity load, no spring:"]
    for cc in CASES:
        t += [f"{cc}: stock leader max {j[cc]['hand_force_stock_leader_N']['max']:.1f} N (median {j[cc]['hand_force_stock_leader_N']['median']:.1f})", f"      long leader max {j[cc]['hand_force_long_leader_N']['max']:.1f} N"]
    t += ["", "joint torque max, stock leader (N m):", "  " + ", ".join(f"{n} {v:.2f}" for n, v in zip(["pan", "lift", "elbow", "wflex"], j[c]["gravity_torque_stock_leader_Nm_max"][:4])), "", "(model: the follower's gripper mass stands in for", "the leader's handle; real leader parts differ)"]
    ax[1].text(0, 0.95, "\n".join(t), fontsize=15, va="top")
    save(fig, "07_hand_effort", "Holding the stock leader still, with no spring, takes about 3 N at the handle (a hypothetical long leader 3.6 N: weight was not the problem, strength was: the lengthened leader's parts were only good for 10-14 N of hand force in the FE). Model estimate from gravity torques at the operator poses; weigh the real leader to confirm.")


def fig_real():
    r = np.load(R / "real_replay.npz"); ra = J("real_replay.json")
    ep = r["episode"]; fig, ax = plt.subplots(1, 3, figsize=(16, 7.5), gridspec_kw=dict(width_ratios=[1.2, 1.2, 1]))
    e = 1; m = ep == e
    for k, (key, col, lab) in enumerate((("P_stock", LEAD, "stock arm (what was recorded)"), ("P_long", FOL, "long arm, same angles"))):
        x, y = top(r[key][m]); ax[k].plot(x, y, color=col, lw=2.2); ax[k].plot(x[0], y[0], "ko")
        ax[k].set_aspect("equal"); ax[k].plot(0, 0, "k^", ms=10); ax[k].set_title(lab + f"\nepisode {e}: king a3 to g1"); ax[k].set_xlim(-300, 300); ax[k].set_ylim(-20, 560); ax[k].set_xlabel("lateral (mm)")
        if k == 0:  # his board, relative to the pan axis
            cell, ctr = 0.2475 / 8, (0.0, 0.238)
            for i in range(9):
                xs = (ctr[0] - 4 * cell + i * cell) * 1000
                ax[k].plot([xs, xs], [(ctr[1] - 4 * cell - 0.0388) * 1000, (ctr[1] + 4 * cell - 0.0388) * 1000], color="#bbb", lw=1)
                ys = (ctr[1] - 4 * cell + i * cell - 0.0388) * 1000
                ax[k].plot([(ctr[0] - 4 * cell) * 1000, (ctr[0] + 4 * cell) * 1000], [ys, ys], color="#bbb", lw=1)
        else:
            cell, ctr = 0.2475 / 8, (0.0, 0.238)
            ax[k].plot([-123.75, 123.75, 123.75, -123.75, -123.75], [(ctr[1] - 4 * cell - 0.0388) * 1000, (ctr[1] - 4 * cell - 0.0388) * 1000, (ctr[1] + 4 * cell - 0.0388) * 1000, (ctr[1] + 4 * cell - 0.0388) * 1000, (ctr[1] - 4 * cell - 0.0388) * 1000], color="#bbb")
    ax[0].set_ylabel("forward (mm)")
    rs = np.linalg.norm(r["P_stock"][:, :2], axis=1) * 1000; rl = np.linalg.norm(r["P_long"][:, :2], axis=1) * 1000
    ax[2].hist(rs, bins=80, color=LEAD, alpha=0.8, label="stock"); ax[2].hist(rl, bins=80, color=FOL, alpha=0.8, label="long"); ax[2].legend(fontsize=13)
    ax[2].set_xlabel("TCP distance from pan axis (mm), all 61 547 frames"); ax[2].set_title(f"median reach x{ra['radial_scale_median']:.2f}")
    save(fig, "08_real_teleop_on_long_arm", "Real recorded stock teleop (Kripner's 261 king moves, grey = his 31 mm board) replayed as joint angles on the long arm's kinematics: same angles, the tool tip lands about 1.6 times farther out and higher (and the long arm's board is 57 mm, not 31 mm). This is what changes; an operator who watches the follower re-aims.")


def fig_calib():
    fig, ax = plt.subplots(1, 2, figsize=(16, 7), gridspec_kw=dict(width_ratios=[1.4, 1]))
    ticks = [0, 1, 2, 4, 6, 8, 12, 17]
    for c, col, mk in (("e7e5", FOL, "o"), ("a8a6", RED, "s")):
        y = [J(f"replay_{c}_{'nominal' if t == 0 else f'mid{t}'}.json")["err_mm"] for t in ticks]
        ax[0].plot(np.array(ticks) * 0.0879, y, marker=mk, color=col, lw=2.5, ms=9, label=c)
    ax[0].axhline(0.4 * 57, color=GREY, ls="--"); ax[0].text(0.05, 0.4 * 57 + 4, "piece leaves its square", color=GREY, fontsize=12)
    ax[0].set_xlabel("follower calibration midpoint error on every joint (deg)"); ax[0].set_ylabel("piece placement error (mm), OPEN-LOOP replay"); ax[0].set_yscale("log"); ax[0].legend(fontsize=13)
    ax[0].set_title("open-loop replay with a calibration midpoint error on every arm joint")
    ax[0].text(0.03, 0.55, transform=ax[0].transAxes, s="a8a6: the corner grasp is marginal even with a perfect\ncalibration (planner alone 9 mm), so 1 tick already flips it:\ncontact chaos, not a calibration tolerance", fontsize=11.5, color=RED, va="top")
    ax[1].axis("off")
    lt = [J(f"replay_{c}_lift_truncated.json")["err_mm"] for c in CASES]
    ax[1].text(0, 0.95, "\n".join(["LeRobot DEGREES mode:", "  deg = (raw - (range_min + range_max)/2) * 360/4095", "", "Naive calibration of the LONG follower: the spring post", "stops shoulder_lift at -57 deg, so range_min is higher", "than the leader's and the midpoint moves 261 ticks", "= 23 deg (21 deg at the -60 deg hard stop). Every command is that far off.", f"Replay: e7e5 error {lt[0]:.0f} mm, a8a6 {lt[1]:.0f} mm, pieces knocked.", "", "Fix: keep range_min at the post (it is the servo's", "position limit) and add (mid_leader - mid_follower)", "to the lift command in the teleop script, clipped", "at -58 deg. Stock lerobot-teleoperate does not."]), fontsize=14.5, va="top")
    save(fig, "09_calibration", "The one real hazard: calibration midpoints. Open-loop replay is stricter than a human (who corrects while watching): e7e5 survives up to 0.7 deg of midpoint error on every joint and misses its pick at 1.05 deg; the a8a6 corner grasp is marginal even with perfect calibration (planner alone 9 mm), so it flips at 1 tick: that is contact chaos, not a calibration tolerance. The real hazard is the 23 deg midpoint shift of a naive long-follower calibration; match the midpoints with an offset in the teleop script (not by lowering range_min, which is the servo's stop).")


def main():
    fig_overview(); fig_lit(); fig_angles(); fig_tcp(); fig_board(); fig_resolution(); fig_soft(); fig_effort(); fig_real(); fig_calib()


if __name__ == "__main__":
    main()
