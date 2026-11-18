# Bill of materials beyond the printed parts

**Bottom line for the Extended arm: you are probably buying nothing, or only cables.** The two new links use the same servos,
horns and fasteners as the stock links; only the length changes. Reuse everything from the current SO-101 follower.

## Extended arm (the likely pick)

| Item | Qty | Needed? | Notes / source |
| --- | --- | --- | --- |
| STS3215 **12 V**, 1/345 gear, 30 kg*cm, magnetic encoder | follower: 6 (all on one 12 V bus) | **already owned by the user** (answered 2026-11-18) | #31 recommended C018/C047 on shoulder_lift and elbow_flex; since the user owns 12 V servos, the whole follower bus runs at 12 V (see "12 V follower bus"). **Confirm the count: all six, or only some?** |
| STS3215 7.4 V servo, 1/345 gear (C001) | 6 | **reuse** from the current follower | stock follower BOM: 6 x C001 ([SO-ARM100 README](https://github.com/TheRobotStudio/SO-ARM100#sourcing-parts)), about $13.89 each on Alibaba |
| Servo screws (M2 / M3, the bags that come with the servos) | as stock | **reuse** | the new links have the same servo mounts; upstream's BOM does not list screw lengths (they come in the servo bags), and neither does the extended repo |
| Servo horns / "passive horn" | as stock | reuse | |
| Servo 3-pin bus cables, **longer** | follower: 2 (elbow and wrist-flex), plus 1 spare; **leader: the same 2 + 1 spare** | **buy**, per #31: roughly +100 mm on the elbow and wrist-flex cables | The links are 50 mm longer each. We could not verify the lengths in the stock kit, so measure after dry-fitting; a 3-pin Feetech/STS cable is a few dollars (search "STS3215 3-pin cable 300 mm"). Never stretch a cable. The leader is extended too (required), so it needs the same cables. |
| Motor control board (Waveshare), USB-C cable, 7.4 V supply | 1 each | reuse | |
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

### Torque margin (check this: the one real cost of the longer arm)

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

## Leader arm (extended, REQUIRED; see `LEADER.md`)

| Item | Qty | Needed? | Notes |
| --- | --- | --- | --- |
| Printed links | 2 | **print** | the same two extended links, a second time |
| Leader servos: 3 x C046 (1/147), 2 x C044 (1/191), 1 x C001 (1/345), 7.4 V | 6 | **reuse** the existing leader's | gear ratios per joint in `LEADER.md`; upstream: "the leader arm is always 7.4V" |
| Leader handle, trigger, wrist-roll holder | 1 each | **reuse** | leader-only stock parts; oriented copies in `stl/stock_oriented/` if one breaks |
| Leader board, 5 V supply, USB cable | 1 each | **reuse** | the leader keeps its own board and supply; never put the follower's 12 V on it |
| Longer 3-pin cables (+100 mm class) | 2 + 1 spare | buy | as for the follower |
| Spare STS3215 C001 (1/345), 7.4 V | 1-2 | **optional**, buy only if the droop test fails | swap into the leader's elbow (1/191 now) for more friction hold; about $13.89 each on Alibaba per the SO-ARM100 BOM |
| Counterweight / spring / rubber foam | - | optional | droop mitigations in `LEADER.md` |

## 12 V follower bus

The user owns 12 V STS3215 (30 kg*cm) servos. What that needs:

- **Bus board:** the Waveshare Bus Servo Adapter (A) that the SO-101 BOM uses accepts **9-12.6 V**, and Waveshare says the input voltage "must match the servo voltage" ([Waveshare docs](https://docs.waveshare.com/Bus_Servo_Adapter_A)). So the same board works at 12 V. Keep the jumpers where LeRobot's guide says (both on `B`, the USB channel). Check the board you actually have is the (A) model.
- **Supply:** a **12 V, 5 A or more** DC supply with a 5.5 x 2.1 mm barrel plug (SO-ARM100: "a 12V 5A+ power supply instead of a 5V one"; the BOM's current supply is 5 V). Do not power a 12 V bus from the old 5 V supply, and never plug the 12 V supply into the leader's board.
- **One voltage per bus:** all follower servos must be 12 V. If the user owns fewer than six, either buy the rest or do not mix: 7.4 V servos on a 12 V bus can be damaged. Waveshare also warns against mixing ST and SC series servos on one bus.
- **Leader stays 7.4 V** on its own board and 5 V supply: LeRobot reads a leader port and a follower port separately, so two boards and two supplies is the normal setup.
- **Software:** no LeRobot change (same `so101_follower`, same IDs, same 4096-step encoders), but **recalibrate the follower** after swapping servos; the calibration JSON is per arm.
- **Check when first powered:** servo temperature after 10 minutes; if the arm vibrates or buzzes, lower the P coefficient (LeRobot default for the SO-101 is 16) before assuming a fault.
