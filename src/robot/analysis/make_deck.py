#!/usr/bin/env python3
"""Assemble the feh deck results/arm_57mm/feh/ (ordered PNGs + captions/<name>.txt) from the figures written by plots57.py / heat_options.py.
  python make_deck.py --res results/arm_57mm"""
import argparse
import shutil
from pathlib import Path

SLIDES = [
    ("01-01_overview", "fig_overview.png", "Answer: 57 mm squares go ALL GREEN (every square <= 15 deg, pawn and king, plus carry, tray and clock) by lengthening the links only. Stock stays the short default; the minimum change is dU + dF >= 250 mm beyond stock, chosen 'long' = +125 / +125 (upper arm 267 mm, forearm 256 mm), all-green up to 59 mm. Price: shoulder 2.57 N.m peak on the 12 V servo, so a shoulder gravity spring is required on follower and leader."),
    ("02-01_frontier", "fig_frontier.png", "All-green frontier of the link-length changes (dU upper arm, dF forearm, mm beyond stock). Green needs dU >= 100, dF >= 50 and dU + dF >= 250 (numbers = largest all-green board, 59 mm at 125/125); yellow = <= 30 deg only (dU + dF >= 225); extending only one link never works. Right: static shoulder torque grows with the TOTAL (2.5 N.m at 250 mm, any split +-0.04), so the minimum length and the minimum torque coincide."),
    ("02-02_heat_chosen", "fig_heat_chosen.png", "The user's heat map for the chosen point. short (stock): 24/64 green, 18 squares unreachable; Extended +50/+50: 44/64 green; +112.5/+112.5: 62/64 (corners 30 deg); LONG +125/+125: 64/64 green, far rank 15 deg, the rest vertical. Base mid-side, pan axis 60-82 mm from the playing area."),
    ("02-03_heat_other_options", "fig_heat_options.png", "Appendix: the other routes at 57 mm. All green: longer links (+115 / +125), extra joint + 130 mm link (same reach, +1 servo), boom rail over the board (120 mm travel), two stations. Not green: Extended today, lateral rail, depth rail BESIDE the board (far files at 60 deg), table-level depth rail."),
    ("03-01_options_table", "fig_options_table.png", "Every option: 57 mm all-green or not, follower build, leader counterpart, mass and torque, accuracy/IK/software, collisions. Links +125 is the only one that keeps the 6-joint arm the VLA sees; the rail adds a 7th axis, two stations a second arm, the extra joint a servo for no extra reach."),
    ("03-02_reach_envelope", "fig_reach_rz.png", "Why the Extended arm falls short: at the carry height the far corner of a 57 mm board (527 mm from the pan axis) is outside its reach envelope; stock +100 / +125 per link enclose it. Grey lines: pawn and king grasp heights and carry heights."),
    ("03-03_rails", "fig_rails.png", "Rails with the Extended arm: a lateral rail or a depth rail beside the board never gets 57 mm (the far files stay 487 mm away); a depth rail behind White's edge at table level cannot approach closer than 60 mm. Only a boom 135-150 mm over the board with 80-130 mm of travel works (table on the right)."),
    ("04-01_collisions", "fig_collide.png", "MuJoCo collision check of the +125 arm against a board of FIDE-proportioned cylinder pieces: 98% of squares have a collision-free grasp at <= 45 deg with the initial position, 87.5% with all 64 squares occupied (worst case). The base-over-board boom rail: 97% / 89% (<= 30 deg)."),
    ("05-01_torque", "fig_torque.png", "12 V STS3215 torque (stall 2.94 N.m) along pick-and-place with a 60 g king and accelerations: Extended 45 mm board shoulder 1.83 peak (SF 1.6); LONG 57 mm 2.57 peak / 2.03 RMS (SF 1.14). 7.4 V servos (1.91 N.m) cannot hold the shoulder on any option. A shoulder spring cancelling 50% of the static torque gives 1.67 N.m (SF 1.8)."),
    ("06-01_fea_maps", "fig_fea.png", "FEA (scikit-fem voxel model, PLA, 3 g + peak torque, and servo stall 2.94 N.m): stress maps of the stretched stock plates, +125 mm (left) vs stock (right). Peak von Mises 1-6 MPa against 45 MPa yield: the plates are not the weak point."),
    ("06-02_fea_table", "fig_fea_table.png", "FEA numbers for the stretched stock plates (PLA and PETG scale by E): safety factors vs yield and layer strength, tip displacement. All SF >= 7 in the stall (fault) case."),
    ("06-03_fea_candidates", "fig_fea_cand.png", "The print kit's +125 mm candidates: thin two-rail span vs stock section. Strength is fine (3.6 MPa, SF 12) but the thin-rail upper arm is 1.5x more compliant (2.0 mm vs 1.4 mm plate tip at 4 mm voxels, 3.2 mm at 3 mm), about 2.5 vs 1.7 mm of TCP droop at 1 g: cut the upper arm in the stock section."),
    ("07-01_stability", "fig_stability.png", "Base stability: at full reach every arm tips without hold-down (LONG: 6.0 N.m dynamic, 5.3 N.m servo-stall fault about the pan axis). 250 x 250 x 12 mm plate with two rear clamps >= 61 N total (SF 2 dynamic), bolted (4 x M4) because the pan servo can put 2.94 N.m of yaw into friction."),
    ("08-01_leader", "fig_leader.png", "Leader counterpart: same plates as the follower (267 / 256 mm, +8 h and 232 g in the stock section), a shoulder spring (gravity torque 1.86 N.m at full stretch vs 0.85 stock, 1.22 Extended), 1/345 servos on shoulder and elbow. A rail or a second station would need no new leader plates; the extra joint needs a leader joint with an STS3215 encoder and a 7-joint config."),
    ("09-01_recommendation", "fig_recommend.png", "Recommendation: build 'long' = stock +125 / +125 for follower and leader (stock section upper arm, spring, 12 V shoulder and elbow servos), test-print ONE link, measure sag, backlash and servo temperature. Fallbacks: boom rail (keeps today's torques), two arms (scripted play), or stay at a 40 mm all-green board with the planned Extended arm."),
]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--res", default="results/arm_57mm"); a = ap.parse_args()
    res = Path(a.res); feh = res / "feh"; cap = feh / "captions"; cap.mkdir(parents=True, exist_ok=True)
    for name, fig, text in SLIDES:
        src = res / fig
        if not src.exists():
            print("missing", fig); continue
        shutil.copy(src, feh / f"{name}.png"); (cap / f"{name}.txt").write_text(text + "\n")
    print(len(list(feh.glob("*.png"))), "slides in", feh)


if __name__ == "__main__":
    main()
