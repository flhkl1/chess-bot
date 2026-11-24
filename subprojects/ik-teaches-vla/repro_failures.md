# Repro table: IK-player failures in the IK-teaches-VLA smoke chunks (2026-11-19)

Pin: ik-chess `23dd3023c17c2f4a90722dc07309cae3edba1b06` (extracted copy `data/ikteach/pin`, extracted at 07:22 before the first game job started at 07:40, so every game below ran on it). The g004 knock was reproduced by the IK agent and by my reruns (jobs 2101, 2102). Long arm, `--mode wrist --adjust --retries 3`, 57 mm squares. Games are Lichess CC0 prefixes (`data/ikteach/plan/games/gNNN.pgn`). My wrapper `gen_games.py` perturbs ~20% of plies from outside the planner (offset / late_close / nudge, logged in `<prefix>_perturb.json`); a perturbed ply near a failure is flagged below.

| game | ply | SAN | kind | piece set | border | seed | oracle | scan | perturbed plies (type) | failure text | job / log |
|---|---|---|---|---|---|---|---|---|---|---|---|
| g004 | 3 | d4 | normal | dgt_plastic_95 | 0.015 | 4 | False | True | none | after_press: after the clock press (invariant: (b) b_B_1 base z 16.5 mm is not resting on a surface; (b) b_B_1 tilted 97.2 deg; (b) b_N_1 base z 17.1 mm is not resting on a surface; (b) b_N_1 tilted 99.5 deg); not retried retries=0 err=2.5mm t=58.4s knocked=['b_K_0', 'b_Q_0', 'b_B_1', 'b_N_1', 'b_R_1', 'b_P_2', 'b_P_4', 'b_P_5', 'b_P_6', 'b_P_7'] tilt=0 wall=469s | dibs 2028; `data/ikteach/chunk01/g004_log.json`, `.trace.npz` |
| g005 | 11 | O-O | castle | triple_weight_375 | 0.025 | 5 | False | True | 10(nudge) | paused_7.4: paused_7.4 (piece displaced / toppled; announced) after invariant: (b) w_K_0 base z 42.5 mm is not resting on a surface; (b) w_K_0 tilted 96.4 deg; (c) w_K_0 is 29 mm from the centre of g1 retries=0 err=nanmm t=13.7s knocked=[] tilt=8 wall=4343s | dibs 2029; `data/ikteach/chunk01/g005_log.json`, `.trace.npz` |
| g006 | 32 | Nxg7 | capture | wood_championship_375 | 0.035 | 6 | False | True | 7(offset), 9(nudge), 13(offset), 19(late_close), 25(late_close), 32(nudge) | grasp: jaw closed on nothing retries=3 err=nanmm t=6.1s knocked=[] tilt=0 wall=5804s | dibs 2030; `data/ikteach/chunk01/g006_log.json`, `.trace.npz` |
| g007 | 9 | O-O | castle | wood_classic_409 | 0.051 | 7 | True | False | 5(nudge), 7(late_close) | paused_7.4: paused_7.4 (piece displaced / toppled; announced) after verify_target: target g1 not occupied afterwards retries=0 err=nanmm t=15.8s knocked=[] tilt=15 wall=1535s | dibs 2078; `data/ikteach/chunk02/g007_log.json`, `.trace.npz` |
| g008 | 1 | Nc3 | normal | club_3in | 0.015 | 8 | True | False | 1(offset) | after_press: after the clock press (invariant: (b) b_P_1 base z 36.0 mm is not resting on a surface; (b) b_P_1 tilted 100.1 deg; (c) b_P_1 is 30 mm from the centre of a7; (b) b_P_2 base z -0.1 mm is not resting on a surface); not retried retries=0 err=4.9mm t=52.7s knocked=['b_P_1', 'b_P_2', 'b_P_3', 'b_P_4', 'b_P_5', 'b_P_6', 'b_P_7'] tilt=0 wall=221s | dibs 2079; `data/ikteach/chunk02/g008_log.json`, `.trace.npz` |
| g009 | 2 | Nf6 | normal | dubrovnik_375 | 0.025 | 9 | True | True | none | verify_source: source square g8 not occupied retries=3 err=nanmm t=0.0s knocked=[] tilt=0 wall=355s | dibs 2080; `data/ikteach/chunk02/g009_log.json`, `.trace.npz` |

Notes: the failing ply is not in `_log.json` (play_game.py stops before writing it); its output is the dibs job log (`dibs logs <job>`). g008 failed at ply 1 so it wrote no log, trace or perturb file; its settings are the `submit_chunk.sh` cycle for game 8. g005 ply 11 (castle) directly follows a perturbed ply (10, nudge) and g006 ply 32 is itself a perturbed ply (nudge): treat those two as possibly confounded by my wrapper until reproduced unperturbed (chunk 03 runs with the same wrapper; a `--perturb-frac 0` rerun is the clean check). g004 ply 3 had no perturbation; g008 ply 1 WAS perturbed (an offset on the grasp target), so the g008 knock cannot be blamed on or cleared of the planner from this run alone. Both after-press knocks (g004 ply 3, g008 ply 1) are at border 0.015; the three other failures are at borders 0.025 to 0.051.

Reproduce one: `IK_HOLD_ORACLE=<0|1> python ik_chess/scripts/play_game.py --pgn data/ikteach/plan/games/<game>.pgn --arm long --border <b> --mode wrist --adjust [--boardscan] --piece-set <set> --seed <seed> --retries 3 --workers 4 --out-prefix /somewhere/<game>` from the pin's `ik_chess/` directory (the wrapper only adds the perturbations).

## Follow-up runs (2026-11-19, same pin 23dd3023, oracle ON, scan OFF, perturbation OFF unless noted)

| job | game | set | border | seed | max plies | result |
|---|---|---|---|---|---|---|
| 2101 | g008 | club_3in | 0.015 | 8 | 3 | ply 1 Nc3 FAIL after_press: b_P_1 tilted 100.1 deg, b_P_2 not resting (the knock reproduces with NO perturbation) |
| 2102 | g004 | dgt_plastic_95 | 0.015 | 4 | 3 | plies 1-2 ok, ply 3 d4 FAIL after_press: b_P_2 and b_P_4 tilted 99.4 deg (reproduces; IK agent: go-home sweep crosses the black back rank at about 46 mm) |
| 2103 | g008 | club_3in | 0.025 | 8 | 3 | ply 1 Nc3 ok; ply 2 d5 FAIL paused_7.4 "after release: b_P_3 lifted with the retreat" (a 0.025 failure; piece-set dependent?) |
| 2104 | g004 | dgt_plastic_95 | 0.025 | 4 | 3 | 3 of 3 ok (plies 1 and 2 needed one retry each, err 13.7 and 16.6 mm; ply 3 d4 first try, 5.6 mm) |
| 2096 | g030 (AlphaZero) | polyhaven_staunton | 0.025 | 7 | 30 | 30 of 30 ok, 29 first-try, no knocks (perturbations ON, wrapper seed 30); wall 37 min = 74 s/ply, sim 17 s/ply |
| 2097 | g007 | polyhaven_staunton | 0.025 | 7 | 30 | 22 ok (passes the O-O at ply 9 that failed on wood_classic_409 / 0.051); ply 23 Bxe7 capture FAIL paused_7.4: b_N_1 tilted 95.8 deg, not resting (perturbations ON) |

## TELEPORT flags in chunk 05 (polyhaven_staunton, border 0.025, oracle ON, scan OFF, seeds 100+game number, perturbation wrapper ON at 20%)

The arbiter (`python -m ik_chess.arbiter`) flagged TELEPORT on 22 plies of 5 games; the exporter rejects every flagged ply. 6 of the 22 coincide with a perturbation on the same or the previous ply, 16 do not. The chunk-01 games (oracle OFF) had TELEPORTs too (g006 plies 22, 24, 26). Question for the IK agent: real simulator state restores, or arbiter false positives (e.g. a piece settling or a release re-seat)?

| game | ply | SAN | kind | perturbation on this ply | on the previous ply | arbiter message |
|---|---|---|---|---|---|---|
| g010 | 3 | Nc3 | normal | - | - | 1 piece(s) jumped without contact between frames 425 and 426: w_N_0 (max 4.0 mm, 5.0 deg) |
| g010 | 12 | Qc7 | normal | - | - | 1 piece(s) jumped without contact between frames 2246 and 2247: b_Q_0 (max 0.5 mm, 2.3 deg) |
| g010 | 20 | O-O | castle | - | - | 1 piece(s) jumped without contact between frames 4214 and 4215: b_K_0 (max 1.1 mm, 3.7 deg) |
| g010 | 20 | O-O | castle | - | - | 1 piece(s) jumped without contact between frames 4341 and 4342: b_K_0 (max 0.4 mm, 2.2 deg) |
| g010 | 33 | Bxc7 | capture | late_close | - | 1 piece(s) jumped without contact between frames 7335 and 7336: b_Q_0 (max 0.5 mm, 2.5 deg) |
| g010 | 39 | Bd4 | normal | offset | - | 1 piece(s) jumped without contact between frames 8557 and 8558: w_B_0 (max 0.1 mm, 5.4 deg) |
| g011 | 13 | O-O | castle | - | offset | 1 piece(s) jumped without contact between frames 2379 and 2380: w_K_0 (max 1.1 mm, 4.0 deg) |
| g011 | 28 | Qxd2 | capture | - | - | 1 piece(s) jumped without contact between frames 6334 and 6335: b_Q_0 (max 0.6 mm, 2.4 deg) |
| g011 | 35 | Kh1 | normal | - | - | 1 piece(s) jumped without contact between frames 7720 and 7721: w_K_0 (max 1.1 mm, 3.9 deg) |
| g011 | 37 | Nxg3 | capture | nudge | - | 1 piece(s) jumped without contact between frames 8509 and 8510: b_N_1 (max 3.5 mm, 0.4 deg) |
| g011 | 55 | Kg1 | normal | - | - | 1 piece(s) jumped without contact between frames 12593 and 12594: w_K_0 (max 0.5 mm, 2.0 deg) |
| g012 | 26 | O-O-O | castle | - | - | 1 piece(s) jumped without contact between frames 5280 and 5281: b_K_0 (max 0.4 mm, 2.2 deg) |
| g012 | 26 | O-O-O | castle | - | - | 1 piece(s) jumped without contact between frames 5470 and 5471: b_K_0 (max 1.0 mm, 3.6 deg) |
| g012 | 36 | Qe6 | normal | - | - | 1 piece(s) jumped without contact between frames 7833 and 7834: b_Q_0 (max 0.6 mm, 2.4 deg) |
| g012 | 44 | Nd4 | normal | - | late_close | 1 piece(s) jumped without contact between frames 9610 and 9611: b_N_0 (max 0.8 mm, 3.5 deg) |
| g013 | 7 | O-O | castle | - | - | 1 piece(s) jumped without contact between frames 1725 and 1726: w_K_0 (max 0.5 mm, 2.2 deg) |
| g013 | 9 | Re1 | normal | - | nudge | 1 piece(s) jumped without contact between frames 2274 and 2275: w_R_1 (max 0.4 mm, 4.3 deg) |
| g013 | 12 | O-O | castle | nudge | - | 1 piece(s) jumped without contact between frames 3064 and 3065: b_K_0 (max 0.8 mm, 3.6 deg) |
| g013 | 25 | Nh4 | normal | - | - | 1 piece(s) jumped without contact between frames 5907 and 5908: w_N_1 (max 0.5 mm, 2.1 deg) |
| g013 | 26 | ? | ? | - | - | 1 piece(s) jumped without contact between frames 6155 and 6156: w_N_0 (max 0.6 mm, 2.1 deg) |
| g014 | 23 | O-O | castle | nudge | - | 1 piece(s) jumped without contact between frames 4600 and 4601: w_K_0 (max 0.3 mm, 2.2 deg) |
| g014 | 23 | O-O | castle | nudge | - | 1 piece(s) jumped without contact between frames 4742 and 4743: w_K_0 (max 1.1 mm, 3.7 deg) |
| g014 | 25 | Qe2 | normal | - | - | 1 piece(s) jumped without contact between frames 5277 and 5278: w_Q_0 (max 0.4 mm, 2.1 deg) |
| g014 | 30 | O-O | castle | - | - | 1 piece(s) jumped without contact between frames 6606 and 6607: b_K_0 (max 1.0 mm, 3.8 deg) |
| g014 | 38 | hxg5 | capture | - | - | 1 piece(s) jumped without contact between frames 8121 and 8122: w_N_1 (max 4.6 mm, 0.6 deg) |
| g014 | 44 | Kh8 | normal | - | - | 1 piece(s) jumped without contact between frames 9379 and 9380: b_K_0 (max 1.0 mm, 3.3 deg) |
| g014 | 49 | Rxc6 | capture | - | - | 1 piece(s) jumped without contact between frames 10523 and 10524: b_N_0 (max 0.3 mm, 2.3 deg) |

## g013 ply 26 (Nxc3, capture): the knight tilt

Job 2128, `polyhaven_staunton`, border 0.025, seed 113, oracle ON, scan OFF, perturbation wrapper ON (perturbed plies of g013: 8(nudge), 12(nudge), 17(late_close), 19(late_close); ply 26 itself was not perturbed). 25 plies ok, then:

```
26 Nxc3 capture FAIL paused_7.4: paused_7.4 (piece displaced / toppled; announced) after invariant: (b) w_N_0 base z 51.4 mm is not resting on a surface; (b) w_N_0 tilted 128.6 deg retries=0 err=nanmm t=12.5s knocked=[] tilt=0 wall=2546s
```

Paths: `data/ikteach/chunk05/g013_log.json`, `g013.trace.npz`, `g013_arbiter.json`; log via `dibs logs 2128`.

Observation: of the 27 TELEPORT entries, 18 concern a king or queen (the tallest pieces); the jumps are small: at most 4.6 mm and 5.4 deg, 24 of 27 at or under 1.1 mm. That looks like tall pieces re-seating or rocking after release rather than a state restore (`state_restores` is 0 in every log), but the IK agent should classify them.

## New-pin validation regressions (ik-chess 98dad42a8f9eecc4500f8009c69514a0d78a2360, 2026-11-19): same set, border, seeds as the old-pin runs

Settings: `polyhaven_staunton`, border 0.025, seed 100+game number, oracle ON, scan OFF, perturbation wrapper ON (`--perturb-seed` = game number), 4 CPUs. Old pin = 23dd3023. Logs under `data/ikteach/chunk07v2/`.

| game | ply | SAN | new pin result | old pin result | perturbation on this ply | failure text | job |
|---|---|---|---|---|---|---|---|
| g016 | 16 | Nd7 | FAIL after 15 plies ok | passed (43 plies ok, stopped at ply 44 on a tray topple) | offset, 3.84 mm (applied in both runs) | `grasp: jaw closed on nothing retries=3 err=nanmm t=7.4s knocked=[] tilt=0` | dibs 2210 (GPU render) |
| g013 | 48 | Rae8 | FAIL after 47 plies ok (old pin stopped at ply 26, a tray topple) | n/a (ply not reached) | none | `paused_7.4: paused_7.4 (piece displaced / toppled; announced) after release: b_R_0 lifted with the retreat retries=1 err=nanmm t=9.6s knocked=[] tilt=0` | dibs 2209 (CPU render) |

g010 (56 of 56, 54 first-try on both pins) is unchanged. Totals: old pin 124 plies ok over g010, g013, g016; new pin 118. The g016 row is a regression relative to the old pin on an injected 3.84 mm grasp-target offset; the g013 row is the same ride-up-on-release type seen with `club_3in` (job 2103).

### Arbiter audit of the new-pin games (HEAD arbiter 92560a3e on both pins' traces)

> **CORRECTION (2026-11-19, found by the coordinator): this comparison is CONFOUNDED and must not be read as 39% vs 4%.** The arbiter's UNTOUCHED_CONTACT and DISPLACED rules read the per-ply log fields `touches`, `nontarget_max_disp_mm` and `drag`. The old pin's logs (23dd3023) do not have those fields, so the arbiter cannot flag those rules there: 'none' on the old pin means NOT MEASURED. The new pin's logs (98dad42a) have them in all 56 plies; for g010 `nontarget_max_disp_mm` is at most 0.007 mm in every ply, so no neighbour moved, and the 21 touch plies and the DISPLACED flags from `drag` may be the just-released piece (the moving-jaw contact the IK agent is fixing) or its release settle. The like-for-like table below is computed from the TRACES of both pins (ik-chess `touch_report.py` and `src/ikteach/touch_games.py`); the g016 Nd7 offset-grasp regression stands on its own.

| game | pin | plies logged | rejected by the accept filter | SETTLE warnings | violations |
|---|---|---|---|---|---|
| g010 | old 23dd3023 | 56 | 2 (placement error) | 6 | none |
| g010 | new 98dad42a | 56 | 21 | 3 | UNTOUCHED_CONTACT 21, DISPLACED 22 |
| g013 | old | 25 | 2 | 5 | NO_PRESS 2 |
| g013 | new | 47 | 22 | 2 | UNTOUCHED_CONTACT 22, DISPLACED 24, TELEPORT 1 |
| g016 | old | 43 | 1 | 2 | NO_PRESS 2, DISPLACED 1 |
| g016 | new | 15 | 3 | 0 | UNTOUCHED_CONTACT 3, DISPLACED 3 |

Old pin: 5 of 124 plies rejected (4%), 119 usable. New pin: 46 of 118 plies rejected (39%), 72 usable. Nearly every rejected new-pin ply carries BOTH UNTOUCHED_CONTACT and DISPLACED (a non-target piece touched and moved), e.g. g010 plies 1, 7, 10, 12, 15, 20, ...; g013 plies 2, 4, 7, 8, ...; g016 plies 2, 3, 9. The same arbiter reports none of this on the old pin's traces of the same games, so this is not an arbiter change. Question for the IK agent: does 98dad42a drag or brush neighbouring pieces on release or retreat (IK_PLACE_LIFT / IK_RELEASE_RATE defaults)?

### Like-for-like touch comparison from the TRACES (ik-chess HEAD `touch_report.py`, gate 0.5 mm; jobs 2231, 2026-11-19)

Same script, same gate, same layout (long arm, polyhaven_staunton, border 0.025) on both pins' traces. Non-target displacement = a piece not handled in the ply that moved; drag = a released piece that moved more than 0.5 mm between 0.3 s after its release and its next grasp (or the end of the ply).

| game | pin | plies | plies with non-target > 0.5 mm | drag events (plies) | settling in the first 0.3 s after release: median / p95 / max (mm) |
|---|---|---|---|---|---|
| g010 | old 23dd3023 | 56 | 0 | 6 (15, 20, 49) | 0.25 / 6.32 / 15.72 |
| g010 | new 98dad42a | 56 | 0 | 3 (15, 20) | 0.04 / 3.60 / 7.35 |
| g013 | old | 26 | 0 | 8 (7, 12, 26) incl. w_N_0 123.7 mm at ply 26 (the tray topple) | 0.48 / 8.05 / 14.87 |
| g013 | new | 48 | 0 | 5 (7, 12, 48) incl. b_R_0 469.4 mm at ply 48 (the rook ride-up) | 0.41 / 6.16 / 12.67 |
| g016 | old | 44 | 1 (ply 44, b_Q_1 0.8 mm, the tray-topple ply) | 5 (19, 21, 24, 34) incl. w_R_1 23.8 mm at ply 21 | 0.29 / 8.21 / 20.04 |
| g016 | new | 16 | 0 | 0 | 0.14 / 0.58 / 0.67 |

Reading: on trace-based measures the new pin is not worse than the old one: no neighbour moved in any game on either pin (the one 0.8 mm non-target value is on the old pin's tray-topple ply), drag is rarer on the new pin, and release settling is smaller. The earlier 39% rejection figure was an artefact of the new pin logging fields the old pin does not. The new pin's two real regressions remain the g016 Nd7 offset-grasp failure and the g013 Rae8 rook ride-up (b_R_0 dragged 469 mm). Small king and rook drags of 0.5 to 2 mm occur on both pins (plies 7, 12, 15, 20 in the games above): the 0.5 mm drag gate rejects those plies.
