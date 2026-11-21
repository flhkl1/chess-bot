# PLA-only recompute of the long follower (issue #136; umbrella #138): evidence table

> **STATUS (2026-11-21): NOT FINAL. Every row says what is done and what is open.** Material: Bambu PLA Basic on the Bambu X1C, one-piece links (user, 2026-11-20). Numbers are model results with slicer-estimated masses until the printed parts are weighed (#140); nothing is measured on a printed arm. Order of work (#138): masses, FE (including interlayer strength), creep under the spring preload, heat (T7), spring sizing, then #61 (anti-tip with margins) and the long-arm elbow margin (#141).

## 1. Masses (one source of truth) -- DONE as estimates, to be replaced by weighed values

`hardware/so101_extended_print/masses_pla.json` (regenerate with `tools/make_masses.py`; reader `src/robot/arms/pla_masses.py`; test `tests/test_pla_masses.py`). Printed-part masses are the Orca estimates (support material subtracted) of the PLA projects: upper arm 163.3 g, forearm 112.5 g, shoulder bracket 70.9 g, shoes 30 g (pair, not on the arm), wrist mount 12.3 g, slim fingertips 61.7 g (pair). Sim body mass = the stock sim body mass + (PLA part - PLA stock part) [+ half the spring, 13 g]. Result (kg): shoulder 0.1352 (the earlier default 0.100), upper_arm 0.2077 (0.173), lower_arm 0.1639 (0.179); with the slim jaws gripper +0.007, moving jaw -0.002. Effect on the far-pose servo torques: shoulder -1.32 (was -1.33), elbow -1.108 (was -1.132) N.m: the heavier upper arm and the lighter forearm nearly cancel. **Open:** weigh every printed part and write `measured_g`; COM shifts of the extra mass are not modelled.

## 2. Structural FE in PLA with interlayer strength -- OPEN (jobs queued; results below when they finish)

Constants: Bambu PLA Basic data sheet (E 2680 / 2160 MPa, tensile 39 / 35 MPa, 50 % inter-layer knock-down), PLA masses (`STRUCT_PLA_MASSES=1`), same load cases and criteria as `docs/STRUCTURAL_VERIFICATION.md` (SF targets: sustained 3 with creep, transient 2). Runs: `run_fe.py --mat PLA_TDS --tag plam` (forearm, upper arm with the new ear) and `bracket.py --tag plam` (shoulder bracket with the new post). Earlier PLA_TDS results with the old link masses (`results/structural/fe/*_mat_PLA_TDS.json`): upper-arm transient 3.3 (target 2), forearm 4.9; shoulder bracket transient 2.9 (pan flange, stall lateral); bracket sustained at a 55 C wall 2.0 (FAIL).

## 3. Creep under the spring preload -- DONE as a model; the creep model is an ESTIMATE

**The spring is not slack at the rest pose.** Spring force (`/tmp` scripts replaced by `spring_window.py` and the rest-pose evaluation, k 0.33-0.37 N/mm, pull start 73.8 mm): at the centred rest pose q = [-110, 14, 87, -83] deg **9.4-10.5 N permanently**; at READY (lift -39 deg) 0 N; at lift 0: 4.3-5.1 N; far static pose 27.9-31.3 N; peak over the working range 27.5 N (k 0.37), 36.7 N at the hard stop. Any statement that the parked spring load is about 0 N is wrong (README corrected).
Pin stress (hand calculation of `tools/spring_hook_fit.py`: cantilever on its collar, Kt 2, lever 2.3 mm, pin printed standing so it bends across the layers): sigma = 0.21 MPa per N. Sustained allowable across layers = 17.5 MPa (35 MPa z strength x the 50 % knock-down) x f(T), with the 1-year creep-rupture fraction f = 0.35 at 23 C falling to 0.20 at 45 C (PLA Tg - 15 K) and 0.10 at Tg (`materials_study.py`; the PLA anchors come from `docs/STRUCTURAL_VERIFICATION.md` section 6, the shape for other temperatures is an estimate):

| spring force on the pin | sigma (MPa) | SF at 23 C | 30 C | 38 C | 45 C | where it occurs |
| --- | --- | --- | --- | --- | --- | --- |
| 5 N | 1.05 | 5.8 | 5.0 | 4.1 | 3.3 | lift 0 to +10 deg, short holds |
| **10.5 N (PARKED at the rest pose, permanent)** | 2.2 | **2.8** | 2.4 | 2.0 | **1.6** | rest pose: below the target 3 even at room temperature |
| 20 N | 4.2 | 1.5 | 1.3 | 1.0 | 0.8 | many board poses (minutes to hours) |
| 27.5 N (working peak, k 0.37) | 5.8 | 1.1 | 0.9 | 0.7 | 0.6 | far reach; creep time much shorter than a year |
| 31.3 N (far static pose, k 0.37) | 6.6 | 0.9 | 0.8 | 0.7 | 0.5 | |

The 1-year factor is the right one for the PARKED load (months of storage at 10.5 N); for the 20-31 N working loads, which last minutes to hours per session, the creep-rupture strength is higher (an estimate: about 0.5-0.65 of the short-term value for hours), which gives SF about 1.6-2.1 at 23 C for 27.5 N: still below 3. **Verdict: the pin FAILS the creep target at the rest pose (2.8 at 23 C, 1.6 at 45 C) and the working peaks sit at about 1.5-2 even at room temperature.** The ear root (FE, region "transitions") is not the problem: SF 80 at 10.5 N, 30 at 27.5 N (short-term SF 31 at 26.7 N, scaled). Options (cost): park with the spring slack or unhook the spring for storage (a user step; no hardware); a 3 mm steel dowel through the pin into the boss (a new hole, strongest); print the pin along the layers (needs the ear printed standing: changes the one-piece upper arm's orientation or needs a separate printed pin glued in); a lighter spring or a longer free length (less preload, less cancellation: next section). **Measured test (T5):** 24 h at 173 mm (31-37 N) with a reference line, the prototype of #140. Open: the pin FE with the new geometry is a hand calculation only.

## 4. Heat (T7) -- OPEN; the model sets the limit, only a measurement can pass it

Creep-adjusted sustained safety factor of the PLA parts at a pocket-wall temperature T (model of section 3; target 3): upper-arm yoke (horn holes next to the shoulder servo): 4.2 x f(T)/0.35 = **4.2 at 23 C, 3.6 at 30 C, 3.0 at 38 C, 2.4 at 45 C, 1.6 at 55 C**; shoulder bracket: 5.2 x f/0.35 = 5.2 / 4.5 / 3.7 / 3.0 / 2.0. So the yoke reaches the SF 3 target only up to about **38 C**, the bracket up to about 45 C. The gate in `docs/USER_CHECKLIST.md` T7 is therefore two-level: **stop at 45 C (hard, from #140) and treat a steady pocket-wall temperature above 38 C during continuous holding as a FAIL of the sustained criterion** (the 1-year creep fraction is conservative for hours of duty; it is the right one only for a part that is hot and loaded all the time). **No measurement exists yet** (prototype, #140).

## 5. Spring sizing with PLA masses -- DONE (model), spring rate still unmeasured

`spring_window.py` rerun with `STRUCT_PLA_MASSES=1` (`results/structural/spring_window_pla_masses.json`): the shoulder torque cancellation is unchanged (far corner -1.12 N.m at k 0.37 / pull start 73.8 mm, was -1.13); peak spring force 27.5 N; the number of board poses within 0.15 N.m of zero shoulder torque (lash reversal risk) rises from 6 to 8 of 128; the sign pattern (4 positive / 124 negative) is unchanged. No change of free length is needed on this basis. **Open:** the measured rate (hang-weight test, T4) replaces k; the sim's spring model must be updated to the measured value.

## 6. Open items that this file does not close

#61 anti-tip margins and T11 (`docs/ANTI_TIP.md`), the long arm's elbow and shoulder margin against the servo's lead cap (#141, section 7 below when done), #137 fingertips, #5 real board, #71.
