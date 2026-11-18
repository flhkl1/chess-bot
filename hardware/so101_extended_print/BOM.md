# Bill of materials beyond the printed parts

**Bottom line for the Extended arm: you are probably buying nothing, or only cables.** The two new links use the same servos,
horns and fasteners as the stock links; only the length changes. Reuse everything from the current SO-101 follower.

## Extended arm (the likely pick)

| Item | Qty | Needed? | Notes / source |
| --- | --- | --- | --- |
| STS3215 7.4 V servo, 1/345 gear (C001) | 6 | **reuse** from the current follower | stock follower BOM: 6 x C001 ([SO-ARM100 README](https://github.com/TheRobotStudio/SO-ARM100#sourcing-parts)), about $13.89 each on Alibaba |
| Servo screws (M2 / M3, the bags that come with the servos) | as stock | **reuse** | the new links have the same servo mounts; upstream's BOM does not list screw lengths (they come in the servo bags), and neither does the extended repo |
| Servo horns / "passive horn" | as stock | reuse | |
| Servo 3-pin bus cables | 2-3 spare | **check**: probably buy 2-3 longer ones | The links are 50 mm longer, so the cable segments that run along the upper arm and forearm may be too short and pull on the horns. We could **not verify** the lengths in the stock kit. Measure after dry-fitting; a 3-pin Feetech/STS cable is a few dollars (search "STS3215 3-pin cable 300 mm"). Never stretch a cable. |
| Motor control board (Waveshare), USB-C cable, 7.4 V supply | 1 each | reuse | |
| Table clamps | 2 | reuse | longer arm = more tipping moment: clamp both sides of the base |
| Printed parts | | **print** | see `PARTS.md` |
| Filament, PLA | ~200 g must-print (links 155 g + gauges 14 g + wrist mount 14 g + failures) | bring a 1 kg spool | ~$15-20 a spool |
| Wrist camera mount (optional): M3 x 8 mm screws | 2 | optional (#30) | from the mount's README |
| Wrist camera mount: M3 hex nuts | 2 | optional | from the mount's README |
| Wrist camera mount: M2 screws | 4 | optional | "the smaller screws that came with your Feetech servos" |
| Camera, 32x32 UVC (InnoMaker U20CAM-1080P) | 1 | **already on the team list** | [Amazon B0CNCSFQC1](https://www.amazon.com/dp/B0CNCSFQC1) |
| Overhead mount screws | 16 x M2 | optional, pending #20 | from the mount's README |

### The README's "belts and idlers" claim is wrong

rabhishek100's README says the extended build "re-tensions belts" and "reuses the original pulleys and idlers". **The SO-101 has no belts, pulleys or idlers**:
each joint is a direct-drive STS3215 (plus the servo's internal gears), and the stock BOM lists no belts. We treat it as boilerplate copied from another project.
Nothing to buy, and nothing to tension.

### Torque margin (check this: the one real cost of the longer arm)

Longer links raise the torque on the shoulder-lift and elbow servos. A rough hand estimate (our assumed masses, **not measured**):
with the arm stretched out horizontally, the shoulder-lift servo carries about **13 kg*cm** against a 16.5 kg*cm stall (7.4 V C001 servo, 6 V figure from the SO-ARM100 README), i.e. ~80% of stall,
where the stock arm is nearer half. Folded-in poses (which is where chess happens, near the arm) are fine; full horizontal extension is not.
The SO-ARM100 README says a **12 V version (30 kg*cm)** exists; if the arm sags in the stretched pose, the whole bus must move to 12 V servos and a 12 V supply (never mix voltages on one bus).
The arm-choice agent (#31) is checking this; do not buy anything before it reports.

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
