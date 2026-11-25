# Sag compensation and the wrist-camera mass (#314)

**What broke.** `test_pacing_rig::test_sag_compensation_removes_the_measured_hover_sag` passes at 7d7e375c and fails at bfaae43c (bisect, dibs 6226 / 6227), the commit that gave the twin the wrist camera's mass (35 g estimate at the hand-eye centre, 49 mm off the roll axis).
`SagModel.lag = gain x gravity torque of the twin's model`, and the committed gains (`calib/ik_real.json`: lift 0.03685, elbow 0.09209 rad per N.m) were fitted on `runs/20261121_134027` against a camera-less model (re-running `nov21_sag_fit.py` on the pre-camera commit reproduces them exactly). With the camera in the model the predicted hover sag on the held-out run is -10.0 to -10.7 mm against -7.4 mm measured.

**Refitting the gains with the 35 g camera does not fix it** (scan below, `ik_chess/scripts/sag_camera_mass_scan.py`): the held-out residual is 2.6 mm at 35 g (limit 2.0), and the fit run itself gets worse (3.55 mm against its 3.5 limit). The camera changes the pose dependence of the gravity torque, and the two logged hover sessions prefer the model without it.

| camera mass in the sag model (g) | lift / elbow gain fitted on 134027 (rad per N.m) | residual on 134027 (mm, test limit 3.5) | residual on 134416, held out (mm, limit 2.0) | predicted / measured hover sag on 134416 (mm) |
| --- | --- | --- | --- | --- |
| 0 | 0.0369 / 0.0921 | 3.39 | 1.29 | -8.7 / -7.4 |
| 5 | 0.0364 / 0.0915 | 3.42 | 1.50 | -8.9 / -7.4 |
| 10 | 0.0359 / 0.0908 | 3.44 | 1.70 | -9.1 / -7.4 |
| 20 | 0.0350 / 0.0895 | 3.48 | 2.09 | -9.5 / -7.4 |
| 35 | 0.0336 / 0.0875 | 3.55 | 2.64 | -10.0 / -7.4 |
| 50 | 0.0324 / 0.0854 | 3.88 | 3.15 | -10.5 / -7.4 |

Both gains are refit on the fit run at each mass; "both runs" refits give the same ordering (2.5 mm held-out at 35 g, 1.3 at 0 g).

**Reading.** The hover data constrain the camera's effective mass in this torque model to below about 19 g (held-out residual under 2.0 mm). The held-out run is a SINGLE pose, so this is not a measurement of the camera's mass and is not evidence that the 35 g estimate is wrong for the twin's dynamics or collision checks. It is evidence that the sag-fit model and the twin's mass model must not be the same object.

**Fix.** The sag lag is defined on a model with an explicit, stored camera mass (`Config.sag_fit_camera_kg`, default 0 = the model the gains were fitted on); the twin's own camera mass is untouched and still feeds `gravity_torque` (load prediction, `LagPredictor`). The 2.0 mm limit is unchanged. Guard tests: the lag does not move when the twin's camera mass changes, and the committed gains equal a refit of the fit run with the sag model.

**Why the camera must NOT be put back into the sag model (do not "fix" this by re-adding it).** The Nov 21 hover logs were recorded with the real camera on the arm (coordinator, from the rig label and the team). The gains are a regression of the *measured* standing lag on the model's gravity torque, so they already contain the camera's real effect (to the extent that effect scales with the model's torque, which the held-out run supports to 1.3 mm). Adding the modelled 35 g to the torque at prediction time counts the camera twice: once inside the fitted gains and once in the model. A sag model must therefore use the mass model its gains were fitted on. If the camera is ever re-weighed (`masses_pla.json` `wrist_camera.measured_g`, pending) or the fit is redone with the camera in the model, change `sag_fit_camera_kg` AND refit both gains together (`nov21_sag_fit.py`, which now fits against the same model); the guard test `test_the_committed_sag_gains_are_the_fit_of_the_sag_model` fails if only one of the two is changed. The twin's own camera mass stays at its best estimate for dynamics, loads and collisions.

**Open:** more hover logs at varied poses (and a weighed camera + bracket) would decide whether the effective mass is really about 0 to 19 g or the linear gain-times-torque model is missing a pose-dependent term; until then the gains are a fit to one session (as `Config.sag_compensation` already says, default off).
