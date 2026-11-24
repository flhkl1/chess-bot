# BoardSurface: a measured board surface instead of a flat board

Status: DRAFT design note (2026-11-22). Interface, sim boards, planner/world call sites and the accuracy-in-simulation study exist; nothing is validated on the real rig.

**Lead fact.** The team's nov21 "ridge" is not a height bump: it is the hinge gap (in-plane, 2.1 mm) plus a rigid 2.7 deg board tilt; the board is flat to 0.18 mm. A real height field (roll-up warp, a genuine ridge) is new, so the surface is a residual ON TOP of that plane.

## 1. Interface

`BoardSurface` (frozen, hashable, pure numpy; JSON via `to_dict` / `from_dict` / `save` / `load`). Frame: the planner's
scene frame, where `Layout.board_top` is the plane height. A tilted real board stays handled by today's
`Layout.scene_tilt` (nov21 mechanism, unchanged); the surface is the RESIDUAL on top of that plane, so the tilt is never
counted twice.

    z(x, y) = board_top + sum_k c_k B_k(u/a, v/a)       (u, v) = board-local metres, a = 4 * square

Basis: Legendre products with i + j <= order (default 3), plus a KINK term |v| (fold line, ridge if > 0) and a STEP term
sign(v) at the fold between ranks 4 and 5. A flat board has no coefficients.

| Call | Returns |
|---|---|
| `height(xy)`, `residual(xy)` | absolute surface z (m) / height above the plane; scalar or (N,) |
| `normal(xy)`, `tilt_deg(xy)` | unit normal (scene frame), angle to scene vertical |
| `square_xy / square_xyz / square_normal / square_tilt_deg(sq)` | per-square centre, 3-D point, normal, tilt |
| `sigma_z(xy)`, `square_sigma_z(sq)` | 1-sigma height uncertainty from the coefficient covariance (0 if unknown) |
| `max_height(xys)` | highest surface under a path (carry-arc clearance) |
| `from_layout(L)` | zero residual: reproduces today's `square_xy`, `board_top` exactly (tested for team27 and others) |
| `fit_surface(base, pts_xyz, weights)` | least squares + covariance from surface points |
| `ridge_surface`, `rollup_surface` | synthetic ground truth for the sim |

In-plane lattice: `hinge_gap` stays the nov21 mechanism; optional `dxy` (8x8x2) holds measured per-square offsets, so
`square_xy` stays invertible for a measured lattice. `Layout.surface` (optional, default None = flat) will carry it;
`Layout.top_at(xy)`, `Layout.normal_at(xy)` are the planner-facing accessors (None => `board_top`, `[0,0,1]`).

Percep-probe contract: `board_pose` stays the rigid pose (plane); `BoardSurface` is an optional second return /
field next to the `BoardModel` JSON (`notes["surface"]` = `to_dict()`), so old consumers are untouched. The
simul-rail agent builds one surface per rail stop from the same `fit_surface` in that stop's frame.

## 2. Nov21 ridge behaviour (the reference: must not regress)

The team's folding board is NOT a height bump: measured flat to 0.18 mm, halves 0.3 deg apart (`calib/board_model.json`
notes). The nov21 adjustments are (a) `Layout.hinge_gap` in `square_xy` / `square_of_xy` (geometry.py:138,189,197),
(b) the rigid 2.7 deg board tilt by `scene_tilt` (boardlayout.py:100-131, twin.py:289-301, scene.py:286-296),
(c) tests "pawn across the hinge" (real/tests/test_known_failures.py:45, scripts/nov21_validate.py:26). All are
nov21-old behaviour already merged into nov21-int. Regression gate: a zero-residual surface must give plans identical to
today's (`nov21_validate.py`) and `test_flat_parity_with_layout`.

## 3. Estimation (plan)

Wrist camera, several views of the 9x9 lattice corners (ChArUco-free: the printed squares). Pose of view i =
FK(q_i) x hand-eye (`calib/wrist_hand_eye.json`, residual 2.8 mm / 6.4 px on 50 views, so pose error is NOT small).
Bundle adjustment: unknowns = board pose (x, y, yaw) + surface coefficients + per-view 6-DoF pose correction with a
prior (sigma from FK / servo droop, `real/servo_model.py`, NOV21.md: 13 mm low and short at a1/g2). Gauge: with free
per-view corrections the plane offset and tilt are nearly unobservable from the wrist alone, so absolute height is bounded
by the FK / touch calibration, not by the adjustment; what the wrist views CAN give is the SHAPE (residual after the best
plane). Report two numbers: shape error and absolute per-square height; test with iid AND a correlated reach-dependent pose
error (a droop looks exactly like a far-edge warp), empty board and start-position occlusion (ranks 1-2, 7-8 hidden).
The two fixed cameras slot in as extra views with a known pose (no per-view correction) once recalibrated.
**Result (simulation, `ik_chess/scripts/surface_ba_sim.py`, dibs job 4351, median of 6 trials, 12 wrist views, 0.4 px corner noise, order-3 surface, wrist
intrinsics fx 493; plane prior centred on the truth plus a random 1.5 mm offset / 0.3 deg tilt error):**

| Pose error | Occlusion | Shape error rms / max (mm) | Absolute height rms / max (mm) | Flat assumption rms / max (mm) |
|---|---|---|---|---|
| none | empty board | 0.02 / 0.05 | 0.2-0.5 / 0.3-0.6 | roll-up bad 2.7 / 6.8; ridge 2 deg 2.5 / 3.8; roll-up mild 1.2 / 2.9 |
| iid per view (1.6 mm, 0.25 deg) | empty | 0.02 / 0.05 | 0.2-0.5 / 0.4-0.7 | same |
| correlated droop + hand-eye offset | empty | 0.02 / 0.05 | 1.0-1.4 / 1.6-1.9 | same |
| iid + correlated | empty | 0.02 / 0.05 | 1.4-1.6 / 1.9-2.2 | same |
| iid + correlated | start position (ranks 1-2, 7-8 corners hidden) | 0.2-0.4 / 0.4-0.7 | 1.7-2.1 / 2.7-3.1 | same |

Reading, honestly:
- SHAPE (warp profile after removing the best plane) is recovered to about 0.02 mm on an empty board and 0.2-0.4 mm with the start position's corners hidden,
  even under the correlated droop. A flat board under the same occlusion shows a false warp of 0.2-0.5 mm, so that is the noise floor: a warp under about 1 mm
  cannot be called from a start-position view.
- ABSOLUTE height is NOT improved by the wrist views once the pose error is correlated: 1.0-2.1 mm rms, the same size as the flat assumption's own error on a
  mild board (1.2 mm) and better than it only on a bad roll-up (2.7 mm rms, 6.8 mm max). Absolute height is bounded by the plane calibration (touches, FK,
  hand-eye 2.8 mm), as predicted. The sim's plane prior supplies most of the absolute number by construction.
- Therefore the design is: absolute plane from the existing touch/FK calibration, SHAPE from the wrist (or later the fixed pair), and `sigma_z` carries the
  absolute uncertainty (about 0.8 mm predicted, optimistic against the 1-2 mm realised under correlated error; do not trust it below about 2 mm).
- NOT modelled: lens distortion residual, corner-detection failures beyond occlusion, a wrong lattice in-plane (xy) map, painted-line vs true-edge offset, board
  slipping between views, and the real servo droop being different from the 13 mm quadratic assumed here. No real warped-board capture exists, so none of this is
  validated on the rig.


**`sigma_z` is the fit covariance PLUS a plane-calibration term** (`plane_sigma` 1.5 mm offset, `tilt_sigma_deg` 0.5 deg about the board centre, in quadrature;
defaults of `fit_surface`). Without it the fit alone predicted 0.8 mm against a realised 1-2 mm. Coverage of realised error / `sigma_z` per square, 8 trials per case
(`surface_ba_sim.py`, job 4367): over the correlated-pose-error cases pooled, 1 sigma covers 0.70 (N(0,1): 0.683) and 2 sigma covers 1.000 (0.954). Per case, 2 sigma
covers 1.000 everywhere; 1 sigma covers 0.47-0.95 (worst 0.47 flat/start-position/both errors, 0.52-0.64 under the start-position occlusion, 0.75-0.95 on an empty board)
and 0.97-1.00 with no or iid pose error (over-covered). Under correlated error the error is a near-common offset of the whole board, so within a trial the coverage is
all-or-nothing; only the pooled number is N(0,1)-like. USE 2 sigma (about 3 mm) for clearance margins; do not read 1 sigma as a per-square probability. The 1.5 mm / 0.5 deg
was fitted to this sim's own error model (hand-eye 2.8 mm and a 13 mm quadratic droop were ASSUMED), so it is a calibration against the sim, not the rig.

**A warp under about 1 mm is NOT detectable from a start-position view.** With ranks 1-2 and 7-8 hidden by pieces, a perfectly flat board
already shows a false warp of 0.2-0.5 mm rms (0.9 mm max) and the extrapolated ranks are worse; treat any estimated residual below about 1 mm there as zero.
Calibrate the surface on an empty board (shape 0.02 mm), then reuse it for the game.

## 4. Call sites that assume a flat board today (file:line, nov21-int 0cbf4467)

Planner (heights, approach): `ik_chess/motion.py` 288, 449, 587, 665, 698, 754-756, 777, 819, 867, 874, 985, 1044, 1120,
1405-1421, 1499, 1580, 1591, 1698-1706, 1730, 1751 (grasp/place z, slow zone, lift, seat, carry peak); approach tilt
candidates `TILTS` motion.py:30 (should bias by the square normal; re-run the reach map so no square leaves green);
`carry.py` 47, 57 (`arc_clears`: use max surface under the arc); `timelaw.py` 39, 141; `reach.py:21`; `player.py` 450, 565-573,
690-691; `real/session.py` 103 (`plane_slope` into the safety limits), 176 (transit floor), 310, 386 (wrist look z);
`real/twin.py` 289-301 (`plane_slope`, `from_scene`), 409.

Perception: `imaging.py` 35, 37, 151, 159 (square crops / projected squares), `cams.py` 28, 49, 56, 74 (camera aim),
`vision.py` 38, 43, 128, 221, `boardscan.py:127`, `real/refine.py` 38-80 (wrist piece locate: plane at board_top),
`real/wrist_look.py` 59-71 (single plane `n`, `p0`), `real/perception.py:38`, `real/yolo_pieces.py:78`,
`real/find_pieces.py:122`, `real/measure_pieces.py:74`, `real/white_balance.py:73`, `real/camera_mock.py:27`.

Simulation: `scene.py:311-338` (board slab is one box; squares and trays at `board_thick`), `envscene.py:147` (frame
texture); `world.py` 96 (`put`), 142-146, 153 and 179 (`truth_squares`/`sanity` use +-4 mm bands around `board_top`),
166 (`tilt_deg` against world z). `arbiter.py:372` (on-board band) and `PIECE_TOPPLED` measure against world z: on a
sloped square they would false-flag, so measure against the local normal. Trays and the clock stand on the table, not
the board: `tray_slots` stays at `board_top`.

Calibration: `real/boardlayout.py` 44-45 (refuses tilt > ~8 deg: leave), 83 (`board_thick = top_surface_z`), 101 (tilt
mode), `refine_board_model` (rigid dz only; the touch residuals are the first real-world surface data).

## 4b. Status of the call sites (2026-11-23)

Done (use `L.top_at(xy)` / `L.top_max` / `L.normal_at`; identical to `board_top` on a flat board): `motion.py` grasp/place/seat/release heights, hold height, slow zone,
transport and hover ladders (`top_max`), `world.py` put/truth/sanity/tilt (against the local normal), `arbiter.py` on-board band and PIECE_TOPPLED (against the local
normal), `player.py` fell check, `vision.py` board-plane ray (iterated ray-surface intersection) and wrist locate height, `reach.py` per-square grasp heights, `session.py`
transit floor (`top_max`), `scene.py` sim board (tiles). Layout.square_xyz now returns the surface height.
Also done (tests/test_surface_followups.py): approach-tilt candidates ordered nearest the square normal (`Skills.tilts_for`; flat boards and slopes under 1 deg keep the original order), carry
clearance on the surface under each obstacle and arcs from the highest surface under the corridor, safety floor follows the surface residual (`Twin.floor_extra`, `safety.floor_at`).
NOT done: `refine.py` / `wrist_look.py` / `perception.py` / `imaging.py` / `cams.py` crop
heights (waiting on percep-model's `read_view(surface=)`, which takes `BoardSurface.to_reader_frame()`); timelaw tip zone `board_top`; two-robot rail stops.

## 5. Build order

1. Interface + flat parity (done). 2. Ridge and roll-up sim boards (tiles first; `hfield` only if pieces settle within
0.5 mm without jitter). 3. Failing tests: today's flat assumption misplaces pieces/grasps on them. 4. Planner and world
use `L.top_at`. 5. Bundle-adjustment accuracy study (dibs). 6. Perception crops and board pose use the surface.
