# Real check: the measured pawn's in-jaw tilt at TCP 17.5 mm vs about 24 mm (needs-robot, about 10 minutes)

Why: in the simulator the team's measured pawn (28 mm, `calib/piece_profiles.json`) held on the stock arm at the real anchor height (TCP 17.5 mm) is **held but tilts up to 25 degrees in the jaws** with up to 18 mm of slip at pad friction 0.8, while TCP 23-26 mm holds with about 3 degrees and 3 mm (#192 / #217, `ik_chess/assets/sim_grasp_heights.json` header). The real logs (`runs/20261121_181755`) carry no piece pose, so the sim cannot be calibrated against them. This check measures the real number. **It decides whether the sim (contact / squeeze model) or the 5 degree gate is wrong. Until it passes, every height from about 24.5 mm up (pad on the crown / ball head) stays labelled sim-only (`sim_only_candidate`, `needs_robot`) and is never a default of the real arm.**

Rig: the stock SO-101 follower on the 27 mm folding board, rubber-band pads as in the Nov 21 game. The leader stays stock. Do not change anything else.

## What to run
- Two grasps of the same pawn on a central square (for example d5 or e4, a square the stock arm reaches cleanly), same pawn, same pose, **only the TCP grasp height differs**:
  - **A: 17.5 mm** (the height the real arm used on Nov 21).
  - **B: about 24 mm.**
  Set the height with the rig config's per-type fraction of the piece height (`setup.grasp_h_frac` in the rig config, read by `real/twin.py`: pawn 0.625 gives 17.5 mm, 0.857 gives 24 mm of the 28 mm pawn). Use the same runner command as the d5-d4 pick of Nov 21 (`runs/20261121_181755`), stopped after the pick and a 5 cm lift (no place needed).
- Two jaw headings per height. The planner picks the heading; the sim says headings 210, 270 and 330 degrees (world) hold and 30 / 90 have no pose, so use a pawn position / pawn side where the planner picks a heading in 210-330, and repeat once at a clearly different one inside that range. Write down the heading the run reports.
- That is 4 grasps (2 heights x 2 headings). Repeat each twice if time allows.

## How to film
- A phone on a tripod (or propped steady), **from the side, at jaw height**, level, 30-40 cm from the pawn, 1080p 30 fps or better, landscape. The camera looks along the board, perpendicular to the jaw axis if possible (jaws open towards left and right of the frame).
- In frame: the jaws and the pawn (whole pawn and both pads), a **vertical reference** behind (a plumb line, a taped vertical line, or a spirit level standing upright on the board), and a **scale**: the pawn's own base (18.9 mm) or a 30 mm ruler at the same distance.
- Film continuously: approach, close, lift 5 cm, hold 3 s, put back down (or stop). One clip per grasp. Say the height and heading into the clip.

## How to read it (freeze frames at three moments)
1. **Just after the jaws close** (before the lift), 2. **at the top of the 5 cm lift**, 3. **after the 3 s hold**.
- **Tilt** = the change of the pawn's axis angle **relative to the jaws** between frame 1 and frame 3 (not the angle to the vertical: the stock arm grasps with a planned tilt of about 20 degrees, so the pawn is not vertical in the world even when it is held perfectly). Measure the pawn axis (base centre to head centre) and the jaw axis (a line along the fixed jaw) with any image tool (phone photo markup, ImageJ, or a protractor on the screen); in-jaw tilt = angle(frame 3) - angle(frame 1).
- **Slip** = how far the pawn's base centre moved relative to the fixed pad between frame 1 and frame 3, in mm, using the pawn base width as the scale.
- Also write whether the pawn **dropped, rocked or turned** while carried.

## Pass / fail (same numbers as the sim gate)
- **Pass:** in-jaw tilt **<= 5 degrees** and slip **<= 8 mm**, no drop.
- Record the four tilt and slip numbers per grasp.

## What the result means
- A passes (small tilt) and B passes: the real arm holds both; the sim over-tilts the pawn at 17.5 mm (contact / squeeze model: sim-tests' squeeze-limited run, #260 / #253). The sim's 5 degree verdict at 17.5 is then not trusted for the real rig.
- A tilts about 20 degrees or more and B stays under 5 degrees: the sim is right; 17.5 mm is the weaker real height. **Changing the real rig's grasp height is the user's decision (needs-robot).**
- Both tilt: the gate (or the pad friction assumption) needs recalibrating; send the numbers back.

Send the clips or the eight numbers to the grasp agent (or comment on #217). Nothing here commands the arm for us: the user runs it.
