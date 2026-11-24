# Servo tracking model fitted on the logged real runs (#189, #147)

Code: `ik_chess/real/servo_model.py` (`TrackingParams`, `TrackingState`, `tracking_lag_series`, `FIT189`), config `Config.servo_model` (`"tracking"` default, `"dir_gain"` = the older model),
used by the timing law (`real/timing.py`: `TimingParams.servo`), the predicted-clearance path (`twin.py`) and the replayer's expected lag (`session.py`).
Fit and evaluation scripts: `ik_chess/scripts/servo_fit.py`, `servo_fit_eval.py`, `servo_fit_guard.py`, `servo_fit_replan.py`, `servo_fit_lib.py`; results in `ik_chess/scripts/servo_fit_out/`.
Regression test: `ik_chess/real/tests/test_servo_fit.py` (held-out run 20261121_184503).

## Model (per joint j, cmd = the planned configuration the run logged, tau_j = gravity torque of the twin at the command, N m)
    v_j    = EMA(vel_ema_s) of the command speed (time-based step)
    h_j    = play0 + play_per_nm * |tau_j|           half-width of the stick zone
    p_j    = min(max(p_j, cmd - h_j), cmd + h_j)     the joint stays put while the command moves inside +-h of it (a play / backlash operator)
    lag_j  = (cmd - p_j) + grav * tau_j + vel_tau * v_j        measured = cmd - lag
| parameter | pan | lift | elbow | wrist flex | roll | mechanism |
|---|---|---|---|---|---|---|
| grav (deg per N m) | 0 | 3.53 | 3.65 | 3.56 | 0 | P droop, 1/Kp_eff (about 16 N m/rad). No gravity on pan / roll |
| vel_tau (s) | 0.068 | 0.058 | 0.052 | 0.071 | 0.071 | velocity lag of the servo PD (D 32) plus the 6 deg lead cap |
| vel_ema (s) | 0.053 | 0.126 | 0.113 | 0.077 | 0.067 | speed filter (not a physical constant: it sets the smoothing of the speed that drives the lag) |
| play0 (deg) | 0.39 | 0.32 | 0.39 | 0.23 | 0.30 | gearbox backlash + deadband |
| play_per_nm (deg per N m) | 0 | 2.31 | 2.03 | 2.19 | 0 | stiction growing with the load |
Fitted on the 25 clean runs except the held-out game (fold "game" of `servo_fit_out/fit_full.json`); the 13:08 stall run is excluded from every fit.
Not modelled: the lead cap itself (|cmd - measured| above 6 deg on under 1 % of clean arm rows), overload cut-out and stall (faults, `ServoModel`), the jaw (contact dependent).
The logged `cmd` is the PLANNED pose (replay.py logs `q`, not the compensated `q_send`); sag compensation was off in all these runs except possibly the 18:15 leave-home.

## Fit quality, held out BY GROUP (hover / relocate d5a2 / relocate other / hand-eye / game / other: each fold fitted on the other groups), guard metric (high-passed deviation, mm, replay.py EMA, per plan)
Near-piece rows = the old logs' heuristic (jaw active within 1.5 s, or TCP under 55 mm). Medians over 20 runs; all rows over 26 runs.
| model | near amp (pred max / meas max) | near corr | near rms mm | all-rows amp | corr | rms mm |
|---|---|---|---|---|---|---|
| old DIR_GAIN / DIR_TAU | 0.61 | 0.52 | 2.63 | 0.69 | 0.62 | 2.24 |
| tracking, no hysteresis (gravity + velocity only) | 0.45 | 0.57 | 2.94 | - | - | - |
| tracking, constant stick zone (play0 only) | 0.86 | 0.86 | 1.26 | - | - | - |
| tracking (shipped) | 0.88 | 0.92 | 1.05 | 0.82 | 0.84 | 1.49 |
Game run 20261121_184503 (held out alone): near amp 1.00, corr 0.95, rms 0.90 mm (old: 0.56, 0.75, 2.0).
The hysteresis is what closes the gap: without it the model is as bad as the old one. The old up/down gravity gain (2.2-2.5x) is, on these logs, a stick-zone effect (a constant-width stick zone plus ONE gravity gain fits better with fewer parameters).

## Speed-dependent or speed-independent? (matters for #155)
Predicted near-piece maximum, median over runs, with the fitted model: hysteresis + gravity only (velocity term off) is 95 % of the full value in the near-piece rows and 112 % in the post-release retreat windows; gravity + velocity only (no stick zone) is 35 % and 20 %.
So the near-piece deviation is mostly a STEP at the direction reversal (descent to lift, grasp to carry, release to retreat), not a speed effect. Slowing the arm barely changes it (the closed loop of `retime_plan` bottoms out at its 0.3 multiplier floor and still predicts trips).

## Post-release retreat (3 s after the jaw opens at the destination), 11 runs
Measured high-passed maximum 6.0-12.6 mm (median 7.1; above 7.8 mm in 5 of 11). Old model: correlation about 0 on the d5a2 relocates; tracking model: median correlation 0.75 (0.97 on the three runs with the largest deviation), predicted maximum 5.1-5.5 mm on the d5a2 relocates where 6.0-7.2 mm was measured (amplitude about 0.75: still low there).

## Guard with a reconstructed planned clearance (task 2) -- see `servo_fit_guard.py`
The code that ran (pre-merge planner, reproduced to 0.72 deg by `nov21` at ef79313d for the 16:12 d5g7 run, 369 ticks like the event log) has NO clearance or kinds, so none was ever logged. The clearance is the current planner's own
`_exec_clear` (every piece but the handled one, clock, trays, floor) on the logged commanded poses and the real board of that move; the near-piece phase is 2.5 s before the jaw first closes to 3 s after it last opens.
Result on the 20 logged move plans with a board: the 5 mm floor (limit = min(40, max(5, clearance / 2))) is exceeded by the MEASURED deviation in 14 of 20, 16-51 ticks each, by up to 12 mm (limit 5, measured up to 17-20 mm); at the tripped ticks the reconstructed clearance is under 10 mm in 77 % (so the limit is the 5 mm floor), at most 16 mm (limit at most 8 mm).
Caveat: the reconstructed clearance reaches -7 mm at the grasp (arm geoms against the floor / pieces in the twin), so it is a bound, not the plan's clearance. The stall guard (40 mm) trips on the 13:08 run (measured 58 mm, 10 ticks over; predicted 7 mm: a fault, not predicted) and on none of the clean runs.

## Model-relative guard (ROC on the logged runs; `servo_fit_roc.py`, `servo_fit_roc_table.py`)
Trip when MEASURED minus PREDICTED high-passed deviation exceeds m for a whole window W (model = the fold fitted without the run's group). 103 clean plans (22 763 ticks, includes the fast hand-eye views and the game up to the e8g8 fault), two faults with joint logs
(13:08 stall; the e8g8 elbow / wrist-flex stop of the game; 14:53 `145314` aborted with 25.6 deg but its joints.jsonl is empty).
| m (mm) | false-trip plans of 103: tick / 0.25 s / 0.5 s | 13:08 stall: trips after (tick / 0.25 s) | e8g8: trips this long before the tracking abort (tick / 0.25 s / 0.5 s) |
|---|---|---|---|
| 6 | 47 / 33 / 9 | 1.28 / 1.52 s | 1.02 / 0.81 / 0.56 s |
| 8 | 35 / 17 / 1 | 1.32 / 1.56 s | 0.98 / 0.77 / 0.51 s |
| 9 | 23 / 9 / 0 | 1.36 / 1.60 s | 0.94 / 0.73 / 0.47 s |
| 10 | 17 / 5 / 0 | 1.36 / 1.60 s | 0.94 / 0.73 / 0.47 s |
| 12 | 8 / 1 / 0 | 1.40 / 1.64 s | 0.85 / 0.64 / 0.38 s |
| 15 | 1 / 0 / 0 | 1.40 / 1.64 s | 0.81 / 0.60 / 0.34 s |
The worst sustained (0.5 s) residual on any clean plan is 8.2 mm (hand-eye view 3); on the near-piece moves 6-7 mm. A single-tick rule false-trips even at 15 mm, so a window is needed.
The 40 mm absolute guard trips the 13:08 stall at 1.76 s of its 2.12 s plan; the model-relative rule (m 12, W 0.5 s) at 1.40 s (the stall is fast: the gain over 40 mm is 0.4 s). Recommendation: m = 12 mm over 0.5 s, kept alongside the 40 mm absolute guard
(3.8 mm above the worst clean plan; a model fitted on the same session would allow less). Limits: two faults, one session, one arm; the clean plans are the same data the model was fitted on (by group).

## The e8g8 stop (game 20261121_184503, abort "tracking error 17.1 deg for 0.6 s")
At 262.4 s into the run (the last stretch of the castling plan) the plan drives elbow +30 deg/s and wrist flex -32 deg/s together. Both joints follow for 0.3 s, then their measured speeds fall to ZERO while the command goes on; elbow lag 15.2 deg, flex lag -17.1 deg, lift +1.8 deg, pan / roll normal.
Both joints stopped at once, held (the elbow does not sag against its -0.3 N m gravity torque, so torque was ON, unlike an overload cut-out or a latched protection where the joint falls), 0.4 s after the move began. That is a mechanical block, and it is what the team found (docs/NOV21.md,
"Game 1": the wrist camera housing pressed into the shoulder housing, elbow 0.73 rad measured against 0.93 commanded): NOT a recurrence of the #141 latched overload. Caveat: Present_Load, Torque_Enable and Status are not in joints.jsonl, so the torque state is inferred, not read.
Caught by: the tracking-error abort (17 deg for 0.6 s) did stop it; the 40 mm stall guard did not (high-passed peak 23.7 mm); the preflight (Status, Torque_Limit as configured, before each move) cannot see a collision; the model-relative rule (m 12, 0.5 s) trips 0.38 s before the tracking abort. The collision itself is a planner matter (self-clearance of the wrist housing, nov21-old 6cff2f67 / 52056ec6, `b0c28301` on nov21-int; this branch's base does not have it). Suggest logging Present_Load, Torque_Enable and Status per tick.

## Reversal feed-forward (UNVALIDATED on the real arm, default OFF, not wired into the replayer): `servo_model.reversal_feedforward`
Inverts the model: the command is dragged to P* = plan + grav tau + vel_tau v, crossing the whole stick zone (a step of 2 h, 1-2 deg on lift / elbow / flex) at each reversal; h scaled by `gain`. The exact inverse of the velocity term is unstable where vel_tau > 0.7 vel_ema (pan, roll, flex): there the plan's speed is used.
Predicted near-piece deviation on the 20 logged runs with a near-piece phase (median over runs of the per-run maximum; high-passed / absolute vs the plan, mm), plant = the model with its stick zone scaled by the mismatch factor:
| | high-passed median (worst) | absolute median (worst) |
|---|---|---|
| no feed-forward | 13.2 (18.0) | 22.0 (36.6) |
| gain 1.0, plant = model | 3.0 (3.9) | 3.0 (4.1) |
| gain 1.0, plant stick zone x0.5 / x1.5 | 5.7 (8.8) / 5.6 (9.0) | 6.2 (7.9) / 6.1 (9.4) |
| gain 0.5, plant x0.5 / x1.0 / x1.5 | 1.8 (2.5) / 5.7 (7.3) / 9.6 (12.0) | 2.0 (2.6) / 5.3 (8.0) / 9.1 (14.1) |
The residual with the right model (3 mm) is the joints it cannot invert. It also includes the standing droop, so it doubles as sag compensation; the sag compensation of the runner (`sag_compensation`) was never validated either.
A 10-minute real test needs: the stock arm parked and the board-height pad on the table (no piece), the command stream of one logged near-piece move (e.g. the d5 descent and lift), run twice (plain, then with the feed-forward at gain 0.5), joints.jsonl with Present_Position and Present_Load per tick, the side camera recording; success = the measured tip height and the high-passed deviation at the descent / lift reversal within 3 mm of the plan, no overshoot beyond the plan at the reversal (the command steps by 2 h there), no tracking abort. Needs a human at the e-stop; never the first run at full speed. Unknowns it settles: the real stick-zone width (the model is fitted from the logs of one session), whether a 2 h command step is acceptable to the servo, whether the zone is symmetric.

## Rung-0 moves under "clearance >= predicted deviation + 2 mm near pieces" (`servo_fit_rung0.py`, current planner, clean)
17 moves: 15 plan today (d-pawn two refused by the torque / executed-path check; promotion has no IK). Of the 15 EXISTING plans (no re-plan with the margin; a lower bound on "would still plan"), minimum over near-piece ticks of clearance - absolute predicted deviation - 2 mm is >= 0 on:
no feed-forward 7 of 15 (7 of 17 moves); feed-forward gain 1 on the fitted model 12 of 15 (12 of 17); feed-forward gain 0.5 with the real stick zone x0.5 / x1.0 / x1.5 of the model, worst case 7 of 15 (7 of 17).
The failures without it are the knights (-10 to -13 mm), O-O, en passant, h-pawn, a-pawn, e-pawn; planned near-piece clearances are 3-16 mm, so the margin is the stick zone and droop themselves. Nothing here changes the planner.
