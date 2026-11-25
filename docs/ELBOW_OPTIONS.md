# Long-arm elbow: options compared with numbers (#141, #138, bead cb-eckd) -- MODEL RESULTS, NOTHING TESTED ON HARDWARE

Reproduce: `STRUCT_PLA_MASSES=1 python src/robot/analysis/structural/elbow_options.py` -> `docs/elbow_options.json`; figure `docs/elbow_options/elbow_load_before_after.png`.
Model: sim long arm (+140/+150), PLA masses (`masses_pla.json`, slicer estimates, not weighed), 60 g payload, shoulder spring k 0.37, the 254 board poses of `joint_load_margins.py`, plus READY, rest and far static. **Revision 2 (camera added, #235 follow-up).** The first table omitted the whole 35 g wrist camera (mount + board + lens + screws). It is now a 35 g point mass at the hand-eye centre (3, 49, -68) mm in the gripper frame (`STRUCT_WRIST_CAMERA=1`, local patch in `loads.build_model` until `pla_masses.distal_point_masses` lands on #235; assumes the MJCF gripper frame is the calibration's gripper frame). The camera-less run is kept as `docs/elbow_options_nocamera.json`.

| with camera (35 g) | before (no camera) | now |
| --- | --- | --- |
| elbow, board poses | 32.9 % | **36.6 %** (1.076 N.m) |
| elbow READY / far | 29.8 / 37.7 % | 33.4 / 42.3 % |
| shoulder, board, spring k 0.37 | 29.1 % | **35.6 %** |
| shoulder, board, spring k 0.30 | 35.8 % | **42.2 %** |

Both joints are now above the 6 deg cap at P 16 (31.6 % static, about 27 % working), and the shoulder is no longer borderline.

**Key observation.** Over every board pose the forearm stays near horizontal, so the elbow's gravity torque is almost constant (0.92-1.08 N.m with the camera) while the elbow angle swings 136 deg. A spring hooked straight across the elbow gives a torque that follows the joint angle (a sinusoid) and cannot match that: best case (camera-less exploratory run, anchors off the link meshes, force-capped, not built): 32.9 -> 28-31 % with one 25 N spring and about 25 % with two. A **cable over a sheave concentric with the elbow axis** gives a torque R x F(theta) with F = F0 + n k R (theta - theta_ref) (cable path exactly L0 + R x theta). That torque is not constant: for the chosen design it rises from about 12 % to 30 % of stall across -90..+95 deg of elbow angle, so it offsets gravity best at high angles and the residual is largest at the lowest elbow angles (22 % at -75 deg). Its slope is small compared with a spring across the elbow, which is why the board-pose result is a flat-ish 7-22 %.

## Table (with camera; torque in % of 2.94 N.m stall over the board poses; lag at P 16 uses 0.19 deg per %)
| option | elbow before -> after | shoulder | lag (deg) | heat (steady, repo thermal model, 25 C) | cost | effort / what to reprint or buy |
| --- | --- | --- | --- | --- | --- | --- |
| (a) P 24 / P 32, D 48 / 64 | 36.6 -> 36.6 | 35.6-42.2 -> same | elbow 7.0 -> 4.6 / 3.5; shoulder 6.8-8.0 -> 4.5-5.3 / 3.4-4.0. 6 deg capacity 47 % (P 24), 63 % (P 32): **P 24 now leaves only 5-11 pts of spare, P 32 is needed** | unchanged: elbow 57 C steady (limit 45 C) | 0 | register change; low-speed test in `LONG_ARM_JOINT_MARGINS.md`. Risk: oscillation, harder push into obstructions; bad-command torque at P 32 / 6 deg is 63 %, under the 80 % latch |
| (b) elbow sheave, 2 CREEYA 90 mm springs, R 18 mm, preload 24 N total at elbow -60 deg | **36.6 -> 22.4** (READY 33.4 -> 12.9, far 42.3 -> 28.5) | unchanged (cable is internal) | 7.0 -> 4.3 | 57 -> 39 C | about 5 USD, springs owned | sheave (about 13 g, 48 mm OD), upper-arm steel cross-bolt post, tensioner. Spring length 132-190 mm, 9.6-24.3 N each, 22-43 N total on the post in board poses. Rest pose 2.2 -> 26.7 %. Hub fit: forearm/upper arm reprint or clamp-on collar undetermined |
| (b3) same with 3 x 70 mm, R 12 mm, 54 N @ 0 deg | 36.6 -> 20.4 | unchanged | 3.9 | lower | owned | 34-75 N on the post, rest 27.6 %; uses 3 of the 4 70 mm springs |
| (b1) one spring (90 mm, R 18) | 36.6 -> 29.5 | unchanged | 5.6 | | owned | not enough margin |
| (c) lighter forearm / gripper | forearm -30 g = -1.6 pts, -50 g = -2.7 | -4.0 / -6.6 pts | -0.3 | small | 0 | reslice only, 20-30 g is the ceiling. Gripper 3.0 mN.m per g (-10 g = -1.0 elbow, -1.8 shoulder). Payload 3.0 mN.m/g |
| (d) STS3250 elbow | 36.6 -> **22.0 % of its 4.9 N.m** | +1.6 pts (19.5 g at the elbow) | 4.2 (inference) | **no better: 65 C steady (same amps, 1.2 ohm)** | about 74-99 USD (unverified) | see below; driver must declare `sts3250` |
| (d2) STS3250 shoulder too | | 35.6 -> **21.4 %** (k 0.37), 42.2 -> 25.3 % (k 0.30), + elbow servo mass | 4.1 | | 2 servos | same swap for the shoulder |
| (e) combos | sheave + P 24: 22 % at 2.9 deg, 39 C. P 32 alone covers lag for both joints but not heat | | | | | |

### Shoulder options (now needed: 35.6 % at k 0.37, 42.2 % at k 0.30)
The shoulder spring is the lever (elbow options do not touch the shoulder). Sweep of the shoulder spring, rate k (N/mm) and pull-start length L0 (mm), same poses (`shoulder_spring_sweep` in the JSON): torque stays one-signed (no lash reversal) for all rows below.
| spring | shoulder board % | peak spring force over lift -57..+60 deg | shoulder at rest | note |
| --- | --- | --- | --- | --- |
| now: 70 mm pack spring k 0.37, L0 73.8 | 35.6 | 27.5 N | 4.3 % | |
| k 0.30, L0 70 (the spec rate) | 42.2 | 23.4 N | 2.5 % | |
| **60 mm pack spring, k about 0.43 (formula), L0 63.8** | **21.5** | **36.3 N** | 17.2 % | owned, no reprint if the pins/hook geometry allow the shorter spring; peak close to the 40 N rating and the 45 N bracket limit; **permanent rest force and the pin creep case (already failing at 9-10 N) get worse and must be re-checked** |
| k 0.43, L0 70 (60 mm spring + 6 mm cord) | 25.7 | 33.6 N | 11.5 % | safer on force, a cord adds creep |
Rate of the 60 mm spring is estimated (0.43 +-20 %), unmeasured. Gains: P 32 covers lag. STS3250: 21-25 %.

## (d) STS3250: what was verified (primary: Feetech spec sheet, https://evelta.com/content/datasheets/501-STS3250.pdf, edition A/0, 2024-01-16)
- 12 V typical, 6-12 V; stall 50 kg.cm (4.9 N.m) at 4.2 A; rated 16 kg.cm at 1.4 A; terminal resistance 1.2 ohm; Kt 11 kg.cm/A; gear 1/345; backlash <= 0.5 deg; 12-bit magnetic encoder; TTL half-duplex serial, 38400 bps-1 Mbps, ID 0-253; 25T spline OD 5.9 mm, M3x6 horn screw; aluminium case, steel gears; **74.5 g** (STS3215 55 g, DFRobot); overload at >80 % of stall for 2 s, **overcurrent 3.8 A for 2 s**, over-temperature 70 C.
- Outline drawing (page 6) matches the STS3215 drawing in the Feetech STS3215 spec sheet (45.22 x 24.72 x 35 mm, 36.5 mm deep, 12.5 mm hole pitch, four ear holes in the same places). **Caveat:** the STS3250 sheet says 4 x M2.0 (threaded) where the STS3215 sheet says self-tapping screws, and the STS3215 sheet I fetched is the 7.4 V / 19 kg.cm version (Kt, resistance and rated values are not quoted from it). Check a real unit in the printed pocket before relying on it.
- LeRobot (installed `lerobot/motors/feetech/tables.py`): `sts3250` is supported (model number 2825, same control table, 4096 steps). But `so_follower.py` hard-codes `Motor(3, "sts3215", ...)` for the elbow and `connect()` checks the model number (777), so the driver (`teleop_long.py`, the IK runner) must declare the elbow as `sts3250`; the leader stays stock.
- Price/stock: Evelta lists INR 5,685 ex GST, "ships within 24 h" (fetched). USD figures (about 74 for a C002 listing, 97-99 for C001 with bracket, one site backordered) came from search snippets and the pages returned HTTP 429 when fetched: **unverified**. Two vendors disagree on whether C001 is 1/345; the Feetech sheet says 1/345 for STS3250, so buy the 1/345 unit.
- 12 V 5 A supply: holding the elbow draws the same amps (about 0.9 A at 0.97 N.m) as the STS3215, but the peak is up to 3.8 A (overcurrent limit) instead of 2.7 A: cap Max_Torque_Limit (e.g. 60 %) so shoulder + elbow transients cannot exceed the supply.
- Other candidates checked: STS3235 (Switch Science/Waveshare listings: 30 kg.cm, same as now: no gain). Waveshare ST3025 (listing: 40 kg.cm, 4.4 A): spec page not fetched (403), case size unknown. Dynamixel XM430-W350 (https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/): 4.1 N.m at 2.3 A, 82 g, 28.5 x 46.5 x 34 mm, Protocol 2.0: LeRobot supports it but it is a different bus, different case and horn: new pocket and new driver, not recommended.

## Sheave design (concept; no hub fit check yet)
- Sheave R 18 mm fixed to the forearm, concentric with the elbow axis, in a plane about 22 mm outside the link faces (clear of the z=0 shoulder-spring plane). Cable (1 mm braided line) from the rim along the upper arm to a hook on two parallel springs, anchored on a steel cross-bolt post near x = -45 mm on the upper arm (spring length at peak force 190 mm of the 207 mm available (little cable; a shorter pair, 80 mm R 14, gives 23.8 % at 169 mm), rest is cable).
- Spring: CREEYA pack has 4 x 50/60/70 mm and 2 x each of 80-120 mm, 1.2 x 12 mm; rate of other lengths estimated as K70 x 52/(L - 18) with K70 = 0.35 N/mm (wire formula 0.33-0.37, spec 0.30; the measured value is still owed, T4). Per spring 9.6-24.3 N over the full elbow range; rate error +-20 % moves the board result only 22.3-22.5 % (rest 23.9-29.6 %).
- Checked in MuJoCo (forces applied through full inverse dynamics): elbow servo torque change = R x F, shoulder torque change 0.00000 N.m (the cable is internal to the arm subtree).
- `hardware/so101_extended_print/tools/build_elbow_sheave_concept.py` -> `stl/concepts/elbow_sheave_R18_concept.stl` (about 13 g, 48 mm OD, 13.5 mm tall); bolt pattern and bore are placeholders.

## Costs and risks of the sheave (open)
1. **Rest pose:** the elbow servo now holds 21.9 % when parked at rest (was 1.4 %), and **a power-off at the rest pose unfolds the forearm** (spring 0.6 N.m against about 0.04 N.m gravity there) until gravity balances it. Rest-pose power-off fall and anti-tip (#61) must be re-simulated with the spring; check the folded forearm's clearance.
2. **Creep:** 26-45 N permanent on the upper-arm post (the shoulder pin already failed creep at 9-10 N in printed PLA): steel cross-bolt through both rails, FE it. Cable creep, knot slip, derailing from the sheave (flanges), cable length tolerance set by the preload (32 N at -30 deg is set by a measured stretch).
3. More parts that can unhook; one more thing in the camera cable path of the forearm (not checked).
4. Heat model inputs (R_w 1 ohm, R_th 25 K/W) are assumed in `ik_chess/thermal.py`, not measured.

## Recommendation (ranked, with the camera)
1. **Now, free: P 32 + D 64 test (stock arm, then long arm), both joints.** It fixes lag (elbow 7.0 -> 3.5 deg, shoulder 3.4-4.0) but not torque or heat (elbow 57 C steady).
2. **Shoulder: test the 60 mm pack spring** (35.6/42.2 -> 21.5 %) after measuring its rate (T4) and re-running the pin creep and boss check with 36 N peak.
3. **Elbow: build the sheave** (36.6 -> 22.4 %, 57 -> 39 C) if P 32 shows oscillation or the heat test fails; prerequisites: hub fit, steel post FE, rest-pose power-off sim.
4. **Buy STS3250s (74-99 USD each, one or two) only if** those fail: it fixes torque margin (elbow 22 %, shoulder 21-25 % of their stall) but not heat, costs 1.6 pts of shoulder load per elbow swap and needs the driver model change. Heat remains the elbow problem it does not solve.
5. Reslice the forearm lighter (20-30 g) and put the real camera mass in every model.
Sim/test changes: `distal_point_masses()` from #235 in `loads.build_model` (replace my local patch); model the sheave R x F(theta) and the shoulder spring variant in the sim; rest-pose power-off and anti-tip re-sim with the sheave; `sts3250` elbow/shoulder model option in the driver config; T4 spring rates (70, 60, 90 mm).

## Insurance hardware for the sheave (only if we build it) -- ESTIMATES
Hub pattern unknown (no forearm elbow-end CAD in the repo; the concept STL has a placeholder 4 x M3). The post bolt length is an estimate (M5 x 50-60 mm), not fitted. Already in the user's kit: CREEYA pack (elbow uses its 2 x 90 mm, shoulder option 1 of 4 x 60 mm), servo screw bags, M5 spring-pin set (M5 x 40, M5 x 20, DIN 9021 washers, thin nuts), Loctite 243. The shoulder 60 mm spring option needs no purchase.
| item | qty / spec | status |
| --- | --- | --- |
| Dyneema (UHMWPE) braided line, 1.0 mm, about 100 lb test, pre-stretched / low creep | one 10 m spool (about 0.4 m used). Anchor with a figure-8 stopper knot through the sheave's drilled 1.6 mm hole plus thin CA glue; no crimps (they slip on Dyneema) | only if we build it |
| Digital hanging (luggage) scale, 50 kg, 10 g resolution | 1; sets the 24 N preload (+-3 N) and the T4 rate test. Skip if the user already owns the luggage scale named in T13 | only if we build it |
| Stainless welded rings, 3 mm wire, 20-25 mm OD | pack of at least 4; both spring hooks and the line meet on one ring | only if we build it |
| Micro stainless turnbuckles, M4, eye-to-eye | 2; preload tensioner (hardware stores carry 1/4 inch and larger only) | only if we build it |
| Second CREEYA 22-pack | optional spares (the pack has only 2 x 90 mm and both are used) | only if we build it, optional |
| Stainless A2 M3 socket-head assortment (M3 x 6-20 mm), M3 nylon-lock nuts, M3 washers | 1 set; hub screws, count and length depend on the real hub pattern; servo screw bags may cover it (lengths and counts unconfirmed) | only if we build it, insurance |
Not on the list: M5 x 50-60 mm bolts for the upper-arm cross-bolt post (hardware store, same day; reuse the kit's washers, thin nuts, Loctite 243); no bearing (the sheave bolts to the forearm); no crimps.
