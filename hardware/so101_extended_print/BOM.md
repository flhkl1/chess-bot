# Bill of materials beyond the printed parts

**Bottom line for the long arm (stock +125 mm links): servos are already owned (12 V), so you buy cables, a spring per arm, and a base plate.** The new links use the same servos,
horns and fasteners as the stock links; only the length changes. Reuse everything else from the current SO-101.

## Long arm (final, #31)

| Item | Qty | Needed? | Notes / source |
| --- | --- | --- | --- |
| STS3215 **12 V**, 30 kg*cm, magnetic encoder, metal gear | 12 (6 follower + 6 leader) | **already owned, no servo purchase needed** | all on 12 V buses (see "12 V buses" below). **Assumption (user, 2026-11-17): "I have all 12V servos for everything", read as the leader too, so all 12 servos are 12 V STS3215, 30 kg*cm, magnetic encoder, metal gear. If that is wrong for the leader, say so; the 7.4 V fallback is noted in `LEADER.md`.** |
| STS3215 7.4 V servo, 1/345 gear (C001) (old follower servos) | 6 | not needed: replaced by the 12 V servos; keep as spares (7.4 V bus only) | stock follower BOM: 6 x C001 ([SO-ARM100 README](https://github.com/TheRobotStudio/SO-ARM100#sourcing-parts)), about $13.89 each on Alibaba |
| Servo screws (M2 / M3, the bags that come with the servos) | as stock | **reuse** | the new links have the same servo mounts; upstream's BOM does not list screw lengths (they come in the servo bags), and neither does the extended repo |
| Servo horns / "passive horn" | as stock | reuse | |
| Servo 3-pin bus cables, **longer** | follower: 2 (elbow and wrist-flex), plus 1 spare; **leader: the same 2 + 1 spare** | **buy**, per #31: about +250 mm on the elbow and wrist-flex cables vs stock | The links are 125 mm longer each. We could not verify the lengths in the stock kit, so measure after dry-fitting; a 3-pin Feetech/STS cable is a few dollars (search "STS3215 3-pin cable 300 mm"). Never stretch a cable. The leader is extended too (required), so it needs the same cables. |
| Motor control board (Waveshare Bus Servo Adapter A), USB-C cable | 1 each per arm | reuse | board accepts 9-12.6 V |
| **12 V, 5 A or higher DC supply**, 5.5 x 2.1 mm barrel | **2** (one per arm) | **check you have both**; the old 5 V / 7.4 V supply must not be used | see "12 V buses" |
| Table clamps | 2 | reuse | longer arm = more tipping moment: clamp both sides of the base |
| Printed parts | | **print** | see `PARTS.md` |
| Filament, PLA | ~200 g must-print (links 155 g + gauges 14 g + wrist mount 14 g + failures) | bring a 1 kg spool | ~$15-20 a spool |
| Wrist camera mount: M3 x 8 mm screws | 2 | default (#30) | from the mount's README |
| Wrist camera mount: M3 hex nuts | 2 | default | from the mount's README |
| Wrist camera mount: M2 screws | 4 | default | "the smaller screws that came with your Feetech servos" |
| Camera, 32x32 UVC (InnoMaker U20CAM-1080P) | 1 | **already on the team list** (wrist) | [Amazon B0CNCSFQC1](https://www.amazon.com/dp/B0CNCSFQC1) |
| Overhead mount screws | 16 x M2 | **not needed** (overhead camera kept) | from the mount's README |

### The README's "belts and idlers" claim is wrong

rabhishek100's README says the extended build "re-tensions belts" and "reuses the original pulleys and idlers". **The SO-101 has no belts, pulleys or idlers**:
each joint is a direct-drive STS3215 (plus the servo's internal gears), and the stock BOM lists no belts. We treat it as boilerplate copied from another project.
Nothing to buy, and nothing to tension.

### Torque margin (+50 mm figures below are superseded by the +125 mm numbers in "Long arm: springs, base" at the end)

Longer links raise the torque on the shoulder-lift and elbow servos. A rough hand estimate (our assumed masses, **not measured**):
with the arm stretched out horizontally, the shoulder-lift servo carries about **13 kg*cm** against a 16.5 kg*cm stall (7.4 V C001 servo, 6 V figure from the SO-ARM100 README), i.e. ~80% of stall,
where the stock arm is nearer half. Folded-in poses (which is where chess happens, near the arm) are fine; full horizontal extension is not.
The SO-ARM100 README says a **12 V version (30 kg*cm)** exists; if the arm sags in the stretched pose, the whole bus must move to 12 V servos and a 12 V supply (never mix voltages on one bus).
The arm-choice agent (#31) checked this; see the torque numbers below.

## 6-DoF variant (only if #31 picks it, or the combination)

| Item | Qty | Notes |
| --- | --- | --- |
| STS3215 servo for the elbow roll (bus ID 7) | 1 (+1 for a leader) | **gear ratio not documented upstream**: rabhishek100's issue #2 asks exactly that and is unanswered. Buy the same C001 1/345 as the stock follower unless the author answers. |
| Servo cable | 1-2 | |
| Printed parts | see below | `upstream/rabhishek100/stl_files/so101_6dof/SO101_dof6_modified_links_mod.stl` (4 bodies, mesh not watertight, **not yet split / oriented / sliced by us**) |
| Software | | `pip install -e lerobot_robot_so101e` (+ the leader plugin), uses `so101e_follower`; see the upstream README |

## What can be reused from the current arm

Everything electrical (servos 1-6, board, cables, supply, USB cable) and every printed part except the two links. The old stock
upper arm and forearm go to the **leader arm** if you want a second set, or into a drawer.

### Torque numbers (updated with the coordinator's message of the same day)

- **#31's figure, now the reference:** about 1.2 N*m on the shoulder at the far squares of a 45 mm board with a 60 g king = **~65% of the 7.4 V servo's stall and ~43% of a 12 V servo's stall**. Recommendation: **12 V STS3215 1/345 servos on shoulder_lift and elbow_flex** (links above).

#### Earlier estimates, kept for transparency (they disagree a little)

- Ours (hand estimate, assumed masses, fully horizontal): shoulder-lift about 13 kg*cm vs a 16.5 kg*cm stall (the 7.4 V figure the SO-ARM100 README quotes), roughly 80%.
- #31's (at the far board squares with a 60 g king): about 65% of a **19.5 kg*cm** stall for the C001, so its numbers are more favourable.
- Either way it is well above half of stall near full reach. #31 suggests **12 V C018 or C047 (30 kg*cm) on shoulder_lift and elbow_flex**. Warnings: all servos on one bus must run at the same voltage, so mixing 12 V servos with 7.4 V ones means either all six at 12 V with a 12 V supply, or separate buses; and **verify that the Waveshare bus board accepts 12 V** before connecting one (we did not check). (Update 2026-11-18: the user already owns 12 V servos; see "12 V follower bus".)

## Leader arm (long links, REQUIRED; see `LEADER.md`)

**Assumption (user, 2026-11-17): "I have all 12V servos for everything", read as the leader too, so all 12 servos are 12 V STS3215, 30 kg*cm, magnetic encoder, metal gear. If that is wrong for the leader, say so; the 7.4 V fallback is noted in `LEADER.md`.**

| Item | Qty | Needed? | Notes |
| --- | --- | --- | --- |
| Printed links | 2 | **print** | the same two long links, a second time |
| Leader servos | 6 | **already owned: 12 V STS3215 30 kg*cm (assumed, see above)** | all high-ratio (1/345, per the user's servos) instead of the official leader's mixed 1/147-1/345 set |
| Leader handle, trigger, wrist-roll holder | 1 each | **reuse** | leader-only stock parts; oriented copies in `stl/stock_oriented/` if one breaks |
| Leader board, USB cable | 1 each | **reuse** | board accepts 9-12.6 V: it runs on 12 V |
| 12 V, 5 A+ supply for the leader | 1 | check | each arm has its own board and supply |
| Longer 3-pin cables (+250 mm vs stock) | 2 + 1 spare | buy | as for the follower |
| Official lower-ratio 7.4 V leader servos (C046 1/147, C044 1/191) | 0-3 | **only if the leader is too stiff** (fallback) | needs a separate 7.4 V bus (own board + 5 V supply); see `LEADER.md` |
| Counterweight / spring / rubber foam | - | optional, droop is now low-risk | `LEADER.md` |

## 12 V buses (both arms)

Per the user, every servo on both arms is a 12 V STS3215 (30 kg*cm). What that needs:

- **No servo purchase.** Nothing to buy for servos or gears.
- **Bus boards:** the Waveshare Bus Servo Adapter (A) accepts **9-12.6 V**, and Waveshare says the input voltage "must match the servo voltage" ([Waveshare docs](https://docs.waveshare.com/Bus_Servo_Adapter_A)). The same board works for both arms at 12 V. Keep the jumpers where LeRobot's guide says (both on `B`, the USB channel).
- **Supplies:** **each arm needs its own 12 V, 5 A or higher DC supply** (5.5 x 2.1 mm barrel; SO-ARM100: "a 12V 5A+ power supply"). Do not use the old 5 V supply on either bus (12 V servos will not behave at 5 V).
- **One voltage per bus:** do not mix 12 V and 7.4 V servos on one bus (that is also why the 7.4 V leader fallback needs its own bus).
- **Software:** no LeRobot change (same `so101_follower` and `so101_leader`, same IDs, same 4096-step encoders), but **recalibrate both arms** after any servo swap; calibration files are per arm.
- **Check when first powered:** servo temperature after 10 minutes; if an arm vibrates or buzzes, lower the P coefficient (LeRobot default for the SO-101 is 16) before assuming a fault.

## Long arm: springs, base, cables (from the 57 mm study, #31)

| Item | Qty | Needed? | Notes |
| --- | --- | --- | --- |
| Shoulder gravity spring, follower | 1 | **buy** | first design from #31 (`src/robot/analysis/spring_design.py`, PR #44; a fit, untested on hardware): one **extension spring, rate 0.33 N/mm (332 N/m), free length about 93 mm**, stretched to about 169 mm at the extreme pose (about 25 N peak), preload about 10 mm stretched in the vertical pose, tune on the arm. Cancels about half the static shoulder torque (peak 1.92 to 1.03 N*m). Anchors/brackets are **not designed in this kit** (see below) |
| Shoulder gravity spring, leader | 1 | **buy** | same spring and geometry as the follower (#31); roughly halves the load on the leader's 1/345 shoulder servo (1.86 N*m static at full stretch) |
| Base plate | 1 | **make** | 250 x 250 x 12 mm plywood (about 0.7 kg), pan axis at the centre |
| Clamps | 2 per arm | reuse / buy | two rear clamps of 100 N or more, **or** 4 x M4 bolts through the plate (bolt it if yaw matters) |
| 12 V STS3215 1/345 on follower shoulder_lift and elbow_flex | 2+ | **already owned** (all servos are 12 V per the user) | 30 kg*cm = about 2.94 N*m stall; the follower's static load is about 1.8 N*m near horizontal before the spring |
| Leader gears: 1/345 on shoulder and elbow | 2 | per #31 | if the leader is all 12 V 1/345 (assumption above) this is already so; if some leader servos are the old 7.4 V mixed set, swap shoulder and elbow to 1/345 (the follower's freed 7.4 V servos work, on a separate 7.4 V bus) |
| Cables | +250 mm | buy | see above |
| PETG filament | small | optional | only for small parts next to hot servos |

### Spring geometry (from #31; measured from the shoulder_lift axis in the arm plane, r forward, z up)

- **Base anchor:** 120 mm **behind** the axis and 96 mm **above** it (about 0.21 m above the table): a post or bracket. **Caution (ours): it must turn with the shoulder_pan.** A post fixed to the plywood base would leave the arm plane as soon as the arm pans; the post has to be on the pan-rotating shoulder part (the `Rotation_Pitch` / motor-holder side), 120 mm behind the lift axis, which is behind the servo stack and may need a taller bracket than a printed part can safely carry. Not designed here and not checked for clearance with the cables or the lift-servo body.
- **Arm anchor:** on the upper arm, 40 mm out along the link from the axis: a printed or bolted eye on the plate edge.
- The base anchor and the arm anchor sit at the study's fit bounds; if the post cannot reach 96 mm, a longer spring or a lower post works but #31's fit must be redone.
- **Leader:** the same geometry, same spring. The leader's pan also rotates the arm, same caution.
