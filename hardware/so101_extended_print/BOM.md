# Bill of materials beyond the printed parts

**Bottom line for the long arm (upper arm +140 mm, forearm +150 mm): servos are already owned (12 V), so you buy cables, a spring per arm, and a base plate.** The new links use the same servos,
horns and fasteners as the stock links; only the length changes. Reuse everything else from the current SO-101.

## Long arm (final, #31)

| Item | Qty | Needed? | Notes / source |
| --- | --- | --- | --- |
| STS3215 **12 V**, 30 kg*cm, magnetic encoder, metal gear | 12 (6 follower + 6 leader) | **already owned, no servo purchase needed** | all on 12 V buses (see "12 V buses" below). **Assumption (user, 2026-11-17): "I have all 12V servos for everything", read as the leader too, so all 12 servos are 12 V STS3215, 30 kg*cm, magnetic encoder, metal gear. If that is wrong for the leader, say so; the 7.4 V fallback is noted in `LEADER.md`.** |
| STS3215 7.4 V servo, 1/345 gear (C001) (old follower servos) | 6 | not needed: replaced by the 12 V servos; keep as spares (7.4 V bus only) | stock follower BOM: 6 x C001 ([SO-ARM100 README](https://github.com/TheRobotStudio/SO-ARM100#sourcing-parts)), about $13.89 each on Alibaba |
| Servo screws (M2 / M3, the bags that come with the servos) | as stock | **reuse** | the new links have the same servo mounts; upstream's BOM does not list screw lengths (they come in the servo bags), and neither does the extended repo |
| Servo horns / "passive horn" | as stock | reuse | |
| Servo 3-pin bus cables, **longer** | follower: 2 (elbow and wrist-flex), plus 1 spare; **leader: the same 2 + 1 spare** | **buy**, per #31: about +300 mm on the elbow and wrist-flex cables vs stock | The links are 125 mm longer each. We could not verify the lengths in the stock kit, so measure after dry-fitting; a 3-pin Feetech/STS cable is a few dollars (search "STS3215 3-pin cable 300 mm"). Never stretch a cable. The leader is extended too (required), so it needs the same cables. |
| Motor control board (Waveshare Bus Servo Adapter A), USB-C cable | 1 each per arm | reuse | board accepts 9-12.6 V |
| **12 V, 5 A or higher DC supply**, 5.5 x 2.1 mm barrel | **2** (one per arm) | **check you have both**; the old 5 V / 7.4 V supply must not be used | see "12 V buses" |
| Table clamps | optional | fallback only | the plate is held down by four corner screws (see below); rear clamps do not work |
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

### Torque margin (+50 mm figures below are superseded by the +150 mm numbers in "Long arm: springs, base, cables" at the end)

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
| Longer 3-pin cables (+300 mm vs stock) | 2 + 1 spare | buy | as for the follower |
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

## Long arm: springs, base, cables (from the 57 mm study, #31 / PR #52; links and prices in the shopping list of `README.md`)

| Item | Qty | Needed? | Notes |
| --- | --- | --- | --- |
| Extension spring, rate **at least 0.30 N/mm** (0.306 N/mm spec), 70 mm hook-to-hook free length, initial tension 2 N or less, rated for 40 N and 180 mm extended without set | 1 per arm (2) + spares | **buy and test** | spec from #31; a longer free length goes slack near vertical (cancellation 52% at 0.38 N/mm / 70 mm, 32% at 0.31 / 80 mm, 20% at 0.27 / 90 mm); take up excess free length with a non-stretch cord on the arm pin (cord = measured free length minus 70 mm). Amazon assortment (22 springs, 1.2 mm wire, 12 mm OD, 5-12 cm): https://www.amazon.com/clp/B0D1N3DKYJ . No listing states the rate, so measure it (hang-weight test in `README.md`) |
| Printed spring anchors | 1 shoulder bracket + 1 upper arm with ear, per arm | **print** | `stl/springs/Rotation_Pitch_SO101_springpost.stl` (replaces the stock `Rotation_Pitch`) and `stl/long_arm/Upper_arm_SO101_plus140_spring.stl`; no screws or holes needed |
| Base plate | 1 per arm | **make** | 250 x 250 x 12 mm plywood (about 0.7 kg), cut by hand; pan axis 45 mm from the front edge (front edge 68 mm from the playing area, 17 mm clear of a 51 mm border); Baltic birch 12 mm, 12 x 12 in: https://www.amazon.com/12mm-Baltic-Birch-Plywood-Sheets/dp/B07NQQNS7B |
| Hold-downs for the plate: **an M4 T-nut or threaded insert in an 18 mm ply bench board, an M4 x 40 bolt and an O12 washer, one set in each of the 4 corners** (20 mm in from each edge, O5.5 holes); alternative #10 x 50 mm screws with at least 30 mm thread; **plain #8 screws are not enough, and clamps alone are not allowed** (stability study PR #66, `docs/ANTI_TIP.md`) | 4 sets per arm | buy | capacities are assumptions; links in `README.md`; no printed part needed |
| M5 x 20 bolts, nuts and washers | 2 per arm | buy | to bolt the base through its two slots: https://www.amazon.com/Screws-Assortment-Stainless-Washers-Combination/dp/B0F3XV8NYZ |
| 12 V, 5 A or more DC supply, 5.5 x 2.1 mm, UL listed | **2** (one per arm) | check you have both | https://www.amazon.com/12V-5A-Universal-100-240V-Converter/dp/B0C464B3MH or https://www.amazon.com/100-240V-Supply-Adapter-Switching-5-5x2-1mm/dp/B014W2ZC68 |
| 12 V STS3215 1/345, 30 kg*cm (about 2.94 N*m stall) | all servos | **already owned** (all 12 V per the user) | the follower holds about 2.2 N*m static at the shoulder before the spring (1.09 with it); leader gears 1/345 on shoulder and elbow |
| 3-pin servo cables, about +300 mm over stock (elbow and wrist-flex) | 2 + 1 spare per arm | buy | **no confirmed Amazon listing** (STS3215 uses a 3-pin Molex 5264-style 2.54 mm connector, GND / VCC / signal; generic RC extensions will not fit). Buy from the servo seller or crimp 22 AWG pre-crimped cable, e.g. https://www.amazon.com/Keszoox-Connector-Assortment-Compatible-Pre-Crimped/dp/B0DCYYWZT7 (check length and housing first) |
| PETG filament | small | optional | only for small parts next to hot servos |

### Spring geometry (from #31; shoulder_lift axis at the origin, r forward, z up)

- **Base hook:** 110 mm behind and 40 mm above the axis, on the pan-rotating shoulder bracket (a post on the plywood would leave the arm plane when the arm pans). Printed as a strut from the bracket's rear flange (`stl/springs/`).
- **Arm hook:** 58 mm along the upper arm, 25 mm behind the plate centreline, on an ear on the back face of the -y rail; spring plane y = -18.3 mm (the middle of that rail).
- Both pins ride inside the arm's width; the spring path stays at least 7.6 mm from every arm collision geom for shoulder_lift -60..+60 deg (arm agent); our mesh check is in `VERIFY.md`.
- Same spring and geometry on the leader (leader peak static shoulder torque 1.91 to 0.77 N*m).

## Two-piece (spliced) links: extra fasteners and pins (only if you print the split version, issues #60 and #67)

Per split link: **8 x M3 x 20 mm socket cap screws, 8 x M3 nylon-insert (nyloc) nuts and 8 x 3 mm steel dowel pins (the splice carries shear in bearing on the pins)**. Four links (follower and leader, upper arm and forearm) need **32 screws, 32 nyloc nuts and 32 dowel pins**; buy about 50 / 50 / 50 for spares and strip-outs.

| Item | Qty | Link | Notes |
| --- | --- | --- | --- |
| **3 mm steel dowel pins, 24 mm long, hardened, 100 pack** | 1 pack | https://www.amazon.com/Dowel-Through-Hardened-Finish-Quantity/dp/B07FMD9C2K | 24 mm = the rail depth (24.0 mm): the ends sit flush, so chamfer or file them smooth; the listing is titled "M3mm x 24mm Dowel Pins, Steel"; the pin must be a true 3.0 mm (h8/m6) |
| Alternative: 3 x 22 mm dowel pins (ends sit 1 mm inside), 304 stainless, 10 pcs per pack (buy 4) | 4 packs | https://www.amazon.com/uxcell-Stainless-Chamfered-Support-Elements/dp/B0BJ1GDK61 | softer than hardened steel; fine at the 25 N per pin of the hand calculation |
| **3.0 mm drill bit to ream the holes**, turned by hand in a pin vise | 1 | pin vise set with bits 0.8-3.0 mm: https://www.amazon.com/clp/B0GMC5VDKN ; or a 3-10 mm HSS bit set: https://www.amazon.com/Hymnorq-Metric-Titanium-Coated-Twist/dp/B0GV3WWT1Y | the printed hole is 2.85 mm; ream through plate, core and plate together after assembly |
| M3 x 20 mm socket head cap screws, 304 stainless, 100 pcs | 1 pack | https://www.amazon.com/Socket-Screw-Thread-stainless-100pcs/dp/B078CXM81F | alternative pack: https://www.amazon.com/M3x20mm-Stainless-Steel-Socket-Screws/dp/B00XP4PX46 |
| M3 nylon-insert (nyloc) nuts: kit of M3 cap screws, nyloc nuts, hex nuts and washers, 240 pcs | 1 kit | https://www.amazon.com/clp/B00R61A77C | check the kit has nyloc nuts of the normal 4 mm height |
| Hex key 2.5 mm | 1 | any set | for the M3 socket heads |

The clamp-bolt hole is 3.4 mm, the head counterbore 6.2 x 3 mm, the nut pocket 6.1 mm across flats x 4.2 mm, the dowel hole 2.85 mm printed (3.0 mm reamed). No washers under the nuts (the nuts seat in their pockets); do not substitute countersunk or button heads without checking the counterbore.
