# Seating the held piece before the release (`IK_SEAT`, experimental, default off)

**Why.** At jaw friction 0.3 the held piece hangs 2-5 mm above the board when the plan says it is on it (queen 5.2 mm, king 4.3, rook 1.9 in the 30-ply audit; pieces slide up in the pads
while the jaws close and the arm lifts). Released from there it drops, tilts, and a pad drags it: pawns released 1.3-2.5 mm up landed about 11.5 mm off in the motion agent's 8-ply runs.
With the seat the pieces are released 0.9-1.7 mm pressed into the board, post-release motion falls to 0.02-0.5 mm, and mean placement went 4.0 -> 2.6 mm for 11 % more time.

**What it does** (`Skills._seat`, called in `place` after the carry and before the release). The gripper descends from the planned height at `IK_SEAT_SPEED` (4 mm/s) towards 5 mm below it
(`IK_SEAT_MAX`, never exceeded), stops when board contact is sensed, presses `IK_SEAT_PRESS` further under position command, waits 0.1 s, then the release proceeds.
Proposed settings: `IK_SEAT=1 IK_SEAT_SENSE=load IK_SEAT_PRESS=0.002`; `IK_SEAT_TYPES` (comma list, default `king`) limits it to those piece types. Knights are seated too; the step-off (`IK_STEP_OFF`) stays off (not needed at realistic friction).

**Sensing** (`IK_SEAT_SENSE`):
- `oracle` (comparison only): the simulator's piece height (<= 0.3 mm above the board) and piece-board contact. Not available on the real arm.
- `load`: only what the real servos report. During the first ticks of the descent the load of the five arm joints and their tracking error (measured minus commanded position) define a free-descent baseline
  (ticks 3-9). Contact is declared when the largest load change exceeds `IK_SEAT_F_THR` (0.02 N.m) or the largest tracking-error change exceeds `IK_SEAT_E_THR` (0.0005 rad) on two consecutive ticks.
  A piece that is already on the board is sensed within a few ticks (its contact starts the load rise during the baseline window's end), so no "already seated" input is needed.

**Validation (sim, jaw mu 0.3, jobs 3238-3243, frozen 00013d97).** Load against oracle: king e1e2 identical (release height -0.31 mm, released error 2.7 mm); queen d1h5 identical (both reach the 5 mm cap without
contact: it hangs more than 5 mm, which is an in-jaw axial grasp error, not something a deeper blind descent should fix); rook a1a3 released error 4.2 vs 4.1 mm, post-release slide 0.0 mm for both.
The rook differs in release height (load -0.39 mm, oracle -1.23 mm) because the finger pads reach the board before the piece base on the low grasp, so the load rise comes first; it is still released 0.39 mm
below its planned height.
Tests: `tests/test_seat_sense.py` (a seated piece stops within the cap; contact never sensed aborts cleanly at the cap and the move completes).

## Real-arm note (STS3215, for the wrapper under `ik_chess/real/`; the numbers below are estimates, not measurements)

Registers of the Feetech STS3215 control table (as exposed by LeRobot's `FeetechMotorsBus`):

| signal | register | address | size | unit |
|---|---|---|---|---|
| goal position (the command) | `Goal_Position` | 42 | 2 B | 1 step = 360/4096 deg = 0.0015 rad |
| present position | `Present_Position` | 56 | 2 B | same |
| present load | `Present_Load` | 60 | 2 B | 0.1 % of the maximum torque; bit 10 is the direction |
| present current | `Present_Current` | 69 | 2 B | about 6.5 mA per unit |

Tracking error = `Goal_Position` - `Present_Position`. It resolves 0.0015 rad per step. In the sim the stiff servo model (kp about 1000 N.m/rad) shows a contact as only 1e-4 to 2e-4 rad, below that
resolution, so the tracking-error trigger cannot be relied on with a stiff real servo; with a softer position loop it grows. The load/current signal is the one to use.

Expected size. In the sim a contact adds 0.04 N.m (king, 4-5 mm descent) to 0.05-0.2 N.m (pawns, rooks) on the descending joints, over a free-descent drift below 0.006 N.m (a 7:1 to 30:1 margin).
At a 12 V STS3215 stall torque of about 2.9 N.m (30 kg.cm; the 7.4 V part is about half) that is about 1.4 % of full scale for the king (about 14 `Present_Load` units) and 2-7 % for pawns and rooks (20-70 units);
the free-descent drift is under 0.2 % (2 units). Real `Present_Load` noise is unmeasured and is typically a few units, so the king's 14-unit step is a margin of about 3x and the threshold may need setting to
about 6-8 units on the real arm.
**To measure on the bench** (Phase after the build): log `Present_Load` and `Present_Position` of shoulder_lift and elbow_flex at 50 Hz while descending at 4 mm/s onto the board with a piece held, pressing 2 mm
past contact; report free-descent mean and spread, the step at contact, and the load at the 2 mm press. Set `IK_SEAT_F_THR` (converted to units) to half the step, above 5 sigma of the free-descent spread.

## Status: parked, default off (2026-11-20)

- **Ke2 drag (dcc3feba, `release_cases king_e2`, mu 0.3):** without the seat the king is released 4.2 mm above the board; the pad (`r1_gripper/295`) lifts it to 3.0 mm and drops it during the retreat (ticks 10-13), 3.98 mm drag, final error 5.7 mm.
  With `IK_SEAT=1 IK_SEAT_SENSE=load IK_SEAT_PRESS=0.002` the king is released pressed to the board: drag 0.15 mm, final error 2.9 mm. The drag is in the retreat, not the jaw opening (the opening shift is 1.3 mm, the retreat adds the rest).
- **8-ply AlphaZero runs, load against oracle (frozen 623522b7, mu 0.3):** placement per ply, load vs oracle (mm): 2.3/2.1, 1.3/1.0, 4.3/4.2, 3.5/2.7, 3.8/3.6, 1.5/0.9, 3.0/2.7, 0.6/0.6 (means 2.54 vs 2.22); no drag in either run.
  Per-ply differences are 0.0-0.8 mm (plies 4 and 6 exceed 0.5 mm; the runs diverge physically after the first differing release, so single plies are not a like-for-like comparison).
- **Integrated tip (motion agent, 20-ply, mu 0.3, fixed-pad-first):** oracle seat adds little (mean placement 1.7 vs 1.8 mm, max 6.4 vs 5.5, 11 % more time); it fixes the Nxd5 knight (5.5 -> 1.4 mm).
- Decision: not in the default configuration; keep the option for drags that remain (kings). Tests: `tests/test_seat_sense.py`.
