# Real check: P 32 + D 64 on the elbow and shoulder STS3215s, stock arm first, then the long arm (needs-robot, about 1 hour on the stock arm, about 1 more on the long arm)

> **NOT YET RUN ON HARDWARE.** The P/D snippet in step 1.2 is untested: it writes servo registers, so **do not run step 1.2 yet**. A tested `ik_chess/real/set_gains.py` with `--dry-run` (fake-bus unit tests) is coming in a follow-up PR (`set-gains`, link below once opened); until it merges and the doc is switched to it, this check is not on the user's to-do list. Everything else here (reading values with `servo_scan.py`, the `joint_test.py` runs) is read-only or existing tooling.

Why: with the 35 g camera in the model the long arm's elbow needs **36.6 %** of stall over the board poses and the shoulder **35.6 %** (spring k 0.37) to **42.2 %** (k 0.30). LeRobot's default P 16 with its 6 degree lead cap holds only about 31.6 % (about 27 % working), so both joints lag by more than the cap. Raising P is free; the model predicts P 32 cuts the lag to elbow about 3.5 degrees and shoulder 3.4-4.0 degrees at those loads (lag = 0.19 deg per % of stall x 16/P, fitted at 24 % load and extrapolated above it: `docs/ELBOW_OPTIONS.md`, `docs/LONG_ARM_JOINT_MARGINS.md`, #141). **P does not change torque or heat.** This check measures what the model only extrapolates: the lag at 36 %, whether the loop rings, and how hot the elbow really gets. Result decides the next step (sheave, shoulder spring, STS3250).

Rig: the stock SO-101 follower of the Nov 21 rig first (same STS3215s, same registers), arm clamped and the E-stop in reach. The leader stays stock. Nothing else changes: P and D only, on **shoulder_lift (ID 2) and elbow_flex (ID 3)**. Never connect while the arm holds a pose you do not want it to keep (AGENTS.md, #143). Agents do not run any of this.

## 1. Record the current values, then set P and D
1. **Record** (read-only, nothing is written, torque untouched; run it twice, once now and once after setting):
   `python ik_chess/real/servo_scan.py --out /tmp/gains_before.json` (prints P_Coefficient, D_Coefficient, I_Coefficient, Overload_Torque, Protection_Current, Max_Temperature_Limit, Present_Temperature for all six servos; the last committed scan is `calib/servo_scan.json`: P 16, I 0, D 32 everywhere). Paste the P / D / I rows of both runs into the issue.
2. **Set** (**NOT YET RUN ON HARDWARE: do not run this snippet; wait for `set_gains.py`**; arm limp and SUPPORTED, hand-placed in the test pose of section 2, torque off). There is no existing command-line tool for P and D: LeRobot writes them from `position_p_coefficient` / `position_d_coefficient` (default 16 / 32) on every *limp* connect, and `ik_chess/real/driver.py` never passes other values. Use this one-off snippet (it reads, refuses if any servo has torque on, writes only lift and elbow, reads back, then sets goal = present and turns torque ON so the arm holds where you placed it; `disconnect(disable_torque=False)` never drops it). **Not tested on hardware** (written from `servo_scan.py` and LeRobot's own `configure()`):
```
python - <<'PY'
import sys
sys.path.insert(0, "ik_chess")
from real.config import Config
from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus
P, D = 32, 64                                       # edit: 24 / 48 for the fallback, 16 / 32 to restore
cfg = Config.load("calib/ik_real.json")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
bus = FeetechMotorsBus(cfg.port, {n: Motor(i + 1, "sts3215", MotorNormMode.DEGREES) for i, n in enumerate(names)})
bus.connect(handshake=True)
try:
    assert not any(int(bus.read("Torque_Enable", n, normalize=False, num_retry=3)) for n in names), "torque is ON on some servo: stop, support the arm, power-cycle, retry"
    for n in ("shoulder_lift", "elbow_flex"):
        print(n, "before: P", bus.read("P_Coefficient", n, normalize=False), "D", bus.read("D_Coefficient", n, normalize=False))
        bus.write("P_Coefficient", n, P, normalize=False); bus.write("D_Coefficient", n, D, normalize=False)
        print(n, "after:  P", bus.read("P_Coefficient", n, normalize=False), "D", bus.read("D_Coefficient", n, normalize=False))
    for n in names:                                   # goal = present BEFORE any torque comes on (no jump)
        bus.write("Goal_Position", n, int(bus.read("Present_Position", n, normalize=False, num_retry=3)), normalize=False)
    bus.enable_torque(names, num_retry=3)
finally:
    bus.disconnect(disable_torque=False)
PY
```
   The values are the defaults `32` and `64` in the snippet's first lines: edit them for the P 24 / D 48 run and for the restore.
3. **Why the order matters:** the next `joint_test.py` / runner connect finds torque ON, skips LeRobot's `configure()` and so keeps your P / D (they live in the servo's EEPROM). **A connect while the arm is limp runs `configure()` and writes 16 / 32 back.** That is also the restore: see section 5.
4. Run `servo_scan.py` again and check P 32 / D 64 on IDs 2 and 3 and 16 / 32 on the rest. If a write was lost (single packets get lost on this bus), power-cycle with the arm supported and redo.

## 2. What to run on the stock arm (`joint_test.py`; dry run first, then `--execute`, typed confirmation `MOVE THE ARM`)
Start pose: forearm horizontal (the elbow carries the most there), hand-placed and held as in section 1 step 2. **Hang a mass from the closed jaws** to reach the loads of the long arm (each 100 g at the gripper tip, 0.2 m lever with the forearm horizontal, adds about 0.2 N.m = **6.7 % of stall**; read `Present_Load` at the hold to confirm and adjust; raw `Present_Load` is 0-1000 = 0-100 %, divide by 10).
Three settings, same procedure each time, **P 16 / D 32 (baseline, the limp-connect default), P 24 / D 48, P 32 / D 64** (re-run the section 1 snippet between them with the arm limp, supported, in the same pose):
- **Elbow, loads of about 15, 25, 36 and 42 % of stall** (add mass between runs): one joint at 2 degrees per second over a small step, hold 10 s:
  `python ik_chess/real/joint_test.py --joint elbow_flex --steps -5,-10,-5,0 --speed 2 --hold 10 --track_tol 6 --max_temp 55` (dry run without `--execute` first; it prints the twin's predicted gravity torque per waypoint).
- **Shoulder lift, loads of about 15, 25, 36 and 42 %** (about 100 g at the tip adds roughly 11 % there; again read `Present_Load`): same with `--joint shoulder_lift --steps -5,-10,-5,0`.
- **Heat hold, once, at P 32 / D 64 and the elbow at about 36 %:** hold the loaded elbow for **15 minutes** (about two time constants of the repo's thermal model, tau 8 min): `python ik_chess/real/joint_test.py --joint elbow_flex --steps -5 --speed 2 --hold 900 --track_tol 6 --max_temp 55`. Note the room temperature.
- Answer **N** to "Release torque?" at the end (the arm holds); support the arm before answering y.

## 3. What gets logged (already by `joint_test.py`, `runs/test_<time>/log.jsonl`, one row per tick at 20 Hz)
`err_deg` (present - command per joint = the **lag in degrees**), `q_deg`, `cmd_deg`, and per servo `Present_Load`, `Present_Current`, `Present_Temperature`, `Present_Voltage`, `Status`, `Torque_Limit`; `summary.json` has the per-waypoint end error, peak load, current, temperature. Read it with `python scripts/nov21/lag_vs_speed.py runs/test_*` (lag moving median / max, peak load, ABORTED or ok per run). Record the P / D of each run in the run's name or the issue.

## 4. Long arm (only after the stock arm passes; arm clamped per T11, E-stop in reach)
**Existing tools do not log load or temperature on the long arm**: `teleop_long.py` logs only clip events, and its recording counterpart `record_long.py` records `action` (the corrected command actually sent) and `observation.state` (the follower's present position) per frame, so the **lag is action - state in the dataset**, but not load or temperature. (A `--telemetry` flag that sync_reads `Present_Load` / `Present_Temperature` / `Goal_Position` each tick would close this gap; not written.) Interim method:
1. With the long follower limp, supported at READY, run the section 1 snippet for P / D (same lift and elbow; `servo_scan.py` before and after). **Never `lerobot-teleoperate` or `lerobot-record`** (AGENTS.md hard rule; they drive the shoulder about 21 degrees off). Use only `src/robot/arms/leader_stock/teleop_long.py` / `record_long.py`, in three stages: `--dry-run`, then `--check-only --i-am-at-the-robot`, then live with `--i-am-at-the-robot`; connect goes through `safe_connect` (torque ON is kept, so P / D survive).
2. Lag: `record_long.py ... --episode-time-s 40 --i-am-at-the-robot` while the leader is moved **slowly** (a few degrees per second) through three board-like poses (worst case from `docs/LONG_ARM_JOINT_MARGINS.md`: lift 62, elbow -68, wrist +89 on the 100 mm layout, then READY, then a mid-board pose) with holds of 10 s. Read `action - observation.state` per joint at the holds. The lift stays inside the clip limits (-55 .. +100 degrees).
3. Load and temperature: after the run the arm stays energised holding its last goal; run `python ik_chess/real/servo_scan.py --out /tmp/long_holdN.json` (read-only, never touches torque) at each hold, and once every 2 minutes for a 15 minute elbow hold in the worst pose; write down `Present_Load`, `Present_Temperature`, `Status` of IDs 2 and 3.

## 5. Restore (always, at the end of each session)
With the arm limp and supported run the section 1 snippet with `P, D = 16, 32` (edit the defaults), then `servo_scan.py` and check 16 / 32 on IDs 2 and 3 against `/tmp/gains_before.json`. Any later **limp connect through LeRobot also writes 16 / 32**, so an arm that was power-cycled limp is back at the defaults by itself; an arm left energised keeps P 32 / D 64 until you change it.

## Pass / fail (all numbers are model predictions to compare with)
- **Lag at the hold, P 32 / D 64:** **elbow <= about 3.5 degrees at 36 % load and shoulder <= 4 degrees at 36-42 %** (the model: elbow 3.5, shoulder 3.4-4.0), and the P 16 baseline shows the cap problem (elbow lag near 6-7 degrees, or the joint sagging, at 36 %). The lag-vs-load line should stay near 0.19 deg per % x 16/P (0.095 at P 32) within 0.05.
- **No oscillation:** no audible buzz, no visible shake, and at a hold the position peak-to-peak in `q_deg` under 0.3 degrees over 10 s, current ripple under about 15 %.
- **Temperature, elbow at 36 % for 15 minutes at P 32:** the repo's model (R_th 25 K/W, R_w 1 ohm, both ASSUMED) predicts about 57 C steady and about 25 + 32 x (1 - e^(-t / 8 min)), i.e. **about 52 C after 15 minutes at a 25 C room**. Measured at least 5 C below that is a pass for the model; within 5 C is a pass but the elbow needs the thermal scheduler; more than 5 C above, the model underestimates.
- **Load / protection:** peak `Present_Load` on the held elbow under 70 % when stepped in free air (the overload latch is 80 %), no `Status` flag, `Torque_Limit` unchanged.

## What the outcome means
- **Lag passes, no oscillation, temperature at or below the model:** gains fix the lag (the stock arm result carries over to the long arm only after section 4). Torque and heat are unchanged (elbow about 57 C steady): plan the thermal scheduler and decide the sheave only if the 15 minute temperature is above about 50 C or the duty is long. Shoulder: take the 60 mm spring if its load is still above about 27 % at k 0.37.
- **Oscillation or buzz at P 32:** go to P 24 / D 48 (capacity 47 %: only about 10 points of spare at 36 %). If P 24 lags more than 3.5 degrees at 36 %, gains alone are not enough: build the **elbow sheave** (36.6 -> 22.4 %) and the shoulder 60 mm spring, then repeat this check.
- **Lag passes but temperature more than 5 C above the model, or above 55 C:** gains do not help heat; torque must drop: **sheave** (57 -> 39 C in the model), then **STS3250 only if the sheave cannot be built or still fails** (the STS3250 does not reduce heat: same amps).
- **Peak load above 70 %, a Status flag or a protection trip (torque limit dropping):** the servo itself is the limit (#141 H2 / H3): check the gear-ratio code and the back-drive torque (T13), then **STS3250** for that joint.

## Stop conditions (stop, hold the arm, power-cycle with the arm supported, post the log on #141)
- Any oscillation, buzz or visible shake (also if it starts only after a few minutes).
- `Present_Temperature` above **55 C** (median of 5; `--max_temp 55` aborts the stock run; PLA pockets soften near 55 C, the servo cuts torque at 70 C) on any servo.
- `Present_Load` above **60 %** held, or above **70 %** at any tick (the 80 % overload latch drops the servo to 20 % torque or switches it off, #141).
- Tracking error above 6 degrees for 0.5 s (`--track_tol 6`), any `Status` flag 3 ticks in a row, or a drop of `Torque_Limit`.
- The arm sags, drifts, or a servo reads garbled replies (the bus finding of Nov 21): do not retry with the arm unsupported.
For the long arm add: stop on any clip warning you did not expect, and never go above READY load without the clamp (T11).

## Duration
Stock arm: setting P / D (3 times) 3 x 3 minutes, elbow runs 3 settings x 4 loads x about 1 minute, shoulder the same, heat hold 15 minutes, restore 3 minutes: **about 1 hour**. Long arm: setting 5, three-pose recording 10, holds with `servo_scan` 15 + 15, restore 5: **about 1 hour**. Send the log folders (`runs/test_*`), the two `servo_scan` JSONs and the datasets' `meta/teleop_long.json` or the numbers to the elbow / servo agent or comment on #141.
