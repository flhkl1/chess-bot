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
