# Running the IK player on the real SO-101 (draft: the real-arm driver is NOT written yet)

SAFETY: Never command the arm from an agent. Run every command yourself, with a hand on the power switch, the
e-stop within reach, and the arm slowed. Start every new motion in dry-run.

## 1. Hardware
SO-101 follower on a rigid base at the board edge (see issue #31 for the arm choice: the extended +50 mm arm lets the
whole board be reached with a near-vertical gripper); the board flat and clamped; graveyard tray(s) and the clock on the
reachable side; overhead camera where it is plus the diagonal camera (issue #35); wrist camera on the standard
Hex-Nut 32x32 UVC mount (assumed; the integrated mount has no sim model).

## 2. Calibration (mandatory, in this order)
1. Overhead and diagonal cameras: ChArUco intrinsics and extrinsics (`src/robot/calib_charuco.py`, `calib_*`).
2. Board geometry: `board_model.json` (corners, square size, height, yaw) from issue #35's `board_geometry.py`.
3. Joint offsets: the hover check of issue #8. FK-only projection of the wrist camera on the real arm was found to be off
   by about a square, so do not skip this and the next step.
4. WRIST CAMERA HAND-EYE CALIBRATION (required before any wrist-guided grasp): put the ChArUco board on the table, record
   15-25 wrist views at varied poses with the joint state for each; solve camera-to-wrist with `cv2.calibrateHandEye`
   from the FK poses and the board poses; save to `calib/wrist_hand_eye.json` and load it as `mount="calibrated"` in
   `src/robot/wrist_cam.py` (TODO: not implemented yet). Verify: project the board lattice on a live wrist frame; the
   corners must land within about 2 mm.
5. Touch test on the board surface and on a clock button.

## 3. Test sequence (each step after the previous one passes)
Dry-run over all 64 squares (hover, no grasp) -> single pawn pick-and-place -> each piece type -> a capture (victim to
the tray) -> castling -> clock press -> a short game. Slow mode first.

## 4. Recording the demo video
Fixed camera on the board, 1080p, record from the first dry run; keep the clips of failures too.

## 5. Troubleshooting
Arm will not reach a square: raise the base placement or switch to the extended arm. Piece knocked: lower the speed,
check the wrist hand-eye result. Jaw closes on nothing: check the per-type grasp height in `ik_chess/motion.py`.
