# Bill of materials beyond the printed parts

**Bottom line for the long arm (upper arm +140 mm, forearm +150 mm): servos are already owned (12 V), so you buy cables, a spring, PLA filament, a cork-rubber mat and a foam strip (follower only; the leader stays stock; the base is held down by your two C-clamps with printed shoes).** The new links use the same servos,
horns and fasteners as the stock links; only the length changes. Reuse everything else from the current SO-101.

## Cable length rule (the one place it is stated)

Source: `src/robot/arms/VERIFICATION.md` section 9. Each servo cable runs along a link, so a hop grows by 140 mm (lift to elbow) or 150 mm (elbow to wrist), plus 10 % slack: **+155 mm and +165 mm per hop**. The other documents link here; do not restate the numbers.

- **Rule: the new cable must be at least the stock hop cable plus 160 mm long.** The stock lengths have not been measured: measure each stock hop cable (elbow, wrist-flex) before you order.
- A **300 mm cable is enough only if the stock cable is 140 mm or shorter** (140 + 160 = 300). Otherwise use **400 mm or longer**; **900 mm is fine** with the slack coiled and tied clear of the joints. Never stretch a cable.
- **Geometry check of the long hops (2026-11-24, `tools/check_cable_reach.py`, `results/cables/cable_reach_300mm.txt`; STS3215 socket positions from the full-resolution servo mesh, poses from `so101_long.xml`, worst case = straight arm):** servo 2 to 3 (shoulder_lift) is 282 mm socket to socket straight and about 312 mm routed with 10 mm plug stubs (both sockets face away from the route, so the cable turns back); servo 3 to 4 (elbow) is 285 mm and about 305 mm. With 10-15 mm of slack per crossed joint **a 300 mm cable is SHORT by about 15-27 mm** (it only just reaches in a perfectly straight run with no slack: +0 to +8 mm). Hop 1 needs about 327 mm and hop 2 about 320 mm, so **400 mm fits both**. Not modelled: the links' cable channels, and whether the listing's "300 mm" means wire or overall length (listings not opened), so treat the numbers as +-15 mm.
- **Fallback if only the 6 x 300 mm pack is available: splice two 300 mm cables into one of about 550 mm.** Cut one plug off each cable, strip about 6 mm, and solder colour to colour (pin 1 wire to pin 1 wire, GND to GND, VCC to VCC, signal to signal), with a piece of heat-shrink on each wire, the three joints staggered by about 10 mm, and one outer sleeve over all three. Test continuity pin by pin and for no short between pins before plugging in; the result is about 550-570 mm with one plug at each end. One pack of 6 gives 3 spliced cables: two for the long hops plus a spare. A soldered splice is the weak point: keep it on a straight stretch of the link, not across a joint. Use cables of the same wire gauge, and check that the wires are tinned copper that takes solder (listing not opened).
- **Pre-crimped lead kits of 160 mm are too short** (for example the Yoeruyo Mini-SPOX kit B0CL9KWHLG; listing not opened).
- **Double-ended 5264 3-pin cables must be "same direction"** (pin 1 to pin 1 at both ends). A "reverse" cable puts GND on the signal pin and can damage the servo bus.
- The listings below are found by search and their pages were not opened: check length, connector and direction in the listing before buying.

## Long arm (size from #31; the kit is NOT final, see #138)

| Item | Qty | Needed? | Notes / source |
| --- | --- | --- | --- |
| STS3215 **12 V**, 30 kg*cm, magnetic encoder, metal gear | **6 (the follower only)** | **already owned, no servo purchase needed** | the follower bus runs at 12 V (see "12 V bus" below); user: "I have all 12V servos for everything". **The leader stays stock** (user decision, 2026-11-18): it keeps its own servos, board and 5 V supply and is not part of this BOM (`LEADER.md`, `docs/LEADER_STOCK.md`). |
| STS3215 7.4 V servo, 1/345 gear (C001) (old follower servos) | 6 | not needed: the follower's servos are ALREADY 12 V at every joint, on a 12 V supply (user, 2026-12-02); nothing is replaced; any 7.4 V servos are spares (7.4 V bus only) | stock follower BOM: 6 x C001 ([SO-ARM100 README](https://github.com/TheRobotStudio/SO-ARM100#sourcing-parts)), about $13.89 each on Alibaba |
| Servo screws (M2 / M3, the bags that come with the servos) | as stock | **reuse** | the new links have the same servo mounts; upstream's BOM does not list screw lengths (they come in the servo bags), and neither does the extended repo |
| Servo horns / "passive horn" | as stock | reuse | |
| Servo 3-pin bus cables, **longer** | follower: 2 (elbow and wrist-flex), plus 1 spare (the leader is stock: none) | **buy**: length by the [cable length rule](BOM.md#cable-length-rule) (stock hop cable + at least 160 mm; measure the stock cables first) | We could not verify the lengths in the stock kit, so measure after dry-fitting; a 3-pin Feetech/STS cable is a few dollars (search "STS3215 3-pin cable 400 mm"). Never stretch a cable. The leader is extended too (required), so it needs the same cables. |
| Motor control board (Waveshare Bus Servo Adapter A), USB-C cable | 1 for the follower | reuse | board accepts 9-12.6 V |
| **12 V, 5 A or higher DC supply**, 5.5 x 2.1 mm barrel | **1** (for the follower) | check you have it; the old 5 V / 7.4 V supply must not be used on the follower; the leader keeps its stock 5 V supply | see "12 V buses" |
| Table clamps | optional | fallback only | the plate is held down by four corner screws (see below); rear clamps do not work |
| Printed parts | | **print** | see `PARTS.md` |
| Filament, PLA | see the PLA row at the end of this table (about 480 g for the packed plates) | bring a 1 kg spool | ~$15-20 a spool |
| Wrist camera mount: M3 x 8 mm screws | 2 | optional spare only (the long arm reuses Jack's camera and bracket) | from the mount's README |
| Wrist camera mount: M3 hex nuts | 2 | optional spare only | from the mount's README |
| Wrist camera mount: M2 screws | 4 | optional spare only | "the smaller screws that came with your Feetech servos" |
| Camera, 32x32 UVC (InnoMaker U20CAM-1080P) | 1 | **not needed**: the team's wrist camera is Jack's Global Shutter on his bracket, reused on the long arm; only for the optional spare mount | [Amazon B0CNCSFQC1](https://www.amazon.com/dp/B0CNCSFQC1) |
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
| STS3215 servo for the elbow roll (bus ID 7) | 1 | **gear ratio not documented upstream**: rabhishek100's issue #2 asks exactly that and is unanswered. Buy the same C001 1/345 as the stock follower unless the author answers. |
| Servo cable | 1-2 | |
| Printed parts | see below | `upstream/rabhishek100/stl_files/so101_6dof/SO101_dof6_modified_links_mod.stl` (4 bodies, mesh not watertight, **not yet split / oriented / sliced by us**) |
| Software | | `pip install -e lerobot_robot_so101e` uses `so101e_follower`; see the upstream README |

## What can be reused from the current arm

Everything electrical (servos 1-6, board, cables, supply, USB cable) and every printed part except the two links. The old stock
upper arm and forearm stay with the stock **leader arm** (which keeps them) or go into a drawer.

### Torque numbers (updated with the coordinator's message of the same day)

- **#31's figure, now the reference:** about 1.2 N*m on the shoulder at the far squares of a 45 mm board with a 60 g king = **~65% of the 7.4 V servo's stall and ~43% of a 12 V servo's stall**. Recommendation: **12 V STS3215 1/345 servos on shoulder_lift and elbow_flex** (links above).

#### Earlier estimates, kept for transparency (they disagree a little)

- Ours (hand estimate, assumed masses, fully horizontal): shoulder-lift about 13 kg*cm vs a 16.5 kg*cm stall (the 7.4 V figure the SO-ARM100 README quotes), roughly 80%.
- #31's (at the far board squares with a 60 g king): about 65% of a **19.5 kg*cm** stall for the C001, so its numbers are more favourable.
- Either way it is well above half of stall near full reach. #31 suggests **12 V C018 or C047 (30 kg*cm) on shoulder_lift and elbow_flex**. Warnings: all servos on one bus must run at the same voltage, so mixing 12 V servos with 7.4 V ones means either all six at 12 V with a 12 V supply, or separate buses; and **verify that the Waveshare bus board accepts 12 V** before connecting one (we did not check). (Update 2026-11-18: the user already owns 12 V servos; see "12 V follower bus".)

## Leader arm: stays stock (see `LEADER.md`)

Nothing to buy or print for the leader (user decision, 2026-11-18): it keeps its stock links, servos, board, 5 V supply and clamping. Its long-link design is archived in `stl/candidates/leader_long_not_used/`.

## 12 V bus (the follower)

The follower's servos are 12 V STS3215 (30 kg*cm). What that needs:

- **No servo purchase.** Nothing to buy for servos or gears.
- **Bus boards:** the Waveshare Bus Servo Adapter (A) accepts **9-12.6 V**, and Waveshare says the input voltage "must match the servo voltage" ([Waveshare docs](https://docs.waveshare.com/Bus_Servo_Adapter_A)). The same board works at 12 V. Keep the jumpers where LeRobot's guide says (both on `B`, the USB channel).
- **Supply:** **one 12 V, 5 A or higher DC supply for the follower** (5.5 x 2.1 mm barrel; SO-ARM100: "a 12V 5A+ power supply"). The leader keeps its own stock supply. Do not use the old 5 V supply on the follower's bus (12 V servos will not behave at 5 V).
- **One voltage per bus:** do not mix 12 V and 7.4 V servos on one bus (the leader's 7.4 V servos are on their own bus).
- **Software:** no LeRobot change (same `so101_follower` and `so101_leader`, same IDs, same 4096-step encoders), but **recalibrate** after any servo swap; calibration files are per arm.
- **Check when first powered:** servo temperature after 10 minutes; if an arm vibrates or buzzes, lower the P coefficient (LeRobot default for the SO-101 is 16) before assuming a fault.

## Long arm: springs, base, cables (from the 57 mm study, #31 / PR #52; links and prices in the shopping list of `README.md`)

| Item | Qty | Needed? | Notes |
| --- | --- | --- | --- |
| **Extension spring: CREEYA 22-pc assortment, use the 1.2 mm wire x 12 mm OD x 70 mm overall length size** (304 stainless, open C-hooks; rate at least 0.30 N/mm wanted, 0.33-0.37 estimated from the wire formula; initial tension and hook inner diameter not stated by the listing) | 1 box (4 springs of 70 mm; the follower uses 1) | **bought and measured by the user 2026-12-02 (0.335 N/mm, initial tension 3.1 N, 70 mm empty, no set at 180 mm)**: https://www.amazon.com/dp/B0D1N3DKYJ (US$9.92 on 2026-11-18, link verified) | the pins are now M5 steel bolts (the printed octagon pins failed the creep check, #136); the old printed pins were octagons 6.49 mm across corners and fit a hook of inner diameter 7.5 mm or more (photos: about 8-9.3 mm); check that a 7.0 mm drill bit passes through the hook. The listing states no rate: hang-weight test and accept/reject window in `README.md` section 3; the free-length/rate table there says what a different measured rate does |
| **Spring pin hardware (steel, replaces the printed pins; #136)**: **ISO 7380 M5 button-head screws**: 1 x **M5 x 40 mm** (shoulder-bracket anchor) and 1 x **M5 x 25 mm** (upper-arm anchor; fits the thin nut and the regular nut), stainless; **4 x M5 DIN 9021 washers (OD 15 x 1.2; NOT DIN 125: the hook's ID is 9.6 mm)**; **2 x M5 thin nuts (DIN 439, 2.7 mm)**; medium thread locker | 1 set | **M5 x 40: no link yet (any hardware store, ISO 7380 stainless; M5 x 45 also works, cut flush). The earlier link here was the M5 x 35 pack (B01H6PKAHO): that length is TOO SHORT for the bracket (see below), do not buy it.** **M5 x 25: no link yet (any hardware store, ISO 7380 stainless). The M5 x 20 packs linked here before (B0CJ919595, B01H6PKHVI) are the old length: zero margin past the thin nut, too short past the regular nut (see below), do not buy them for this.** **M5 DIN 9021 washers 5.3 x 15 x 1.2, A2, 100 pcs:** https://www.amazon.com/dp/B01N1FA14Q ; alternative: uxcell 5.3 x 15 x 1.2, 304: https://www.amazon.com/dp/B0DX6TD1Q7 (found by search 2026-11-24, listing not opened: check the size in the listing). **M5 DIN 439 thin nuts, 2.7 mm, A2-70, 10 pcs:** https://www.amazon.com/dp/B00U925T6O (found by search 2026-11-24, listing not opened: check the size in the listing). **Loctite 243 (blue, 6 ml):** https://www.amazon.com/dp/B004L439FE (found by search 2026-11-24, listing not opened: check the size in the listing) | head on the OUTER side, nut on the inner face (ASSEMBLY step 8); the printed collar is the boss; `tools/spring_pin_check.py`. **Length check (STL hole lengths 27.0 mm bracket, 9.5 mm upper arm; head outer, nut inner):** under-head length = DIN 9021 washer 1.2 + hook gap 2.4-4.6 + boss + DIN 9021 washer 1.2 + DIN 439 nut 2.7, plus at least 0.8 (one pitch) past the nut: bracket 35.3-37.5 mm, so M5 x 40 (M5 x 35 stops 1.7 mm short of the nut at the modelled 4.6 mm gap); upper arm 17.8-20.0 mm (an earlier text said 17.4-19.6, an arithmetic slip), so M5 x 20 has ZERO margin at the worst 4.6 mm gap (the thread ends exactly one pitch past the nut). **Use M5 x 25 at the upper arm with either nut (2026-11-29):** 5.0-7.2 mm of thread past the thin nut, 3.7-5.9 mm past the regular nut. The tip sits where the fallback check below puts it (the head seats on the outer washer, so the tip position does not depend on the nut): leave it uncut or cut it flush, both clear. **FALLBACK if the DIN 439 thin nuts do not arrive (checked 2026-11-24, `tools/check_anchor_nut_fallback.py`, results in `results/spring_pins/anchor_clearance_nut_fallback_*.txt`): a regular M5 hex nut, DIN 934 (4.0 mm, s = 8) at both anchors, M5 x 40 at the shoulder bracket (needs 36.6-38.8 mm: 2.0-4.2 mm past the nut) and M5 x 25 ISO 7380 at the upper arm (needs 19.1-21.3 mm: 3.7-5.9 mm of thread past the nut; leave it uncut or cut flush, both clear). M5 x 20 is TOO SHORT with the 4.0 mm nut (0.5 mm short at the 4.6 mm gap). A 5.0 mm nylon-insert nut (DIN 985) also fits both (bracket only 1.0 mm past the nut at the 4.6 mm gap: marginal for the nylon insert; use M5 x 45 there, cut flush). Clearance: the thicker nut grows only on the outer side, where the model has no part, so it does not reduce any clearance versus the thin nut (the spring, cables and your hand are not modelled). Full 5 deg sweep (shoulder_lift -55..100, elbow -95..95): at the upper-arm anchor the nut stays at least 11.8 mm and the tip 16.2 mm from every other part (screw head and washer: 5.1 mm to the shoulder bracket at lift -55). At the bracket anchor the nut and tip are 13.7 / 15.8 mm from the arm at lift -55, BUT the model shows the gripper TOUCHING the bracket-anchor hardware (nut and washers, 0 mm) in the fully folded corner, shoulder_lift about 90-100 deg with elbow +95 deg; this is the same with the thin nut (washer and head contact at lift 90-95, nut at 100) and is outside the working range (the board needs about -57..+60), but never drive the follower into that corner. Exact onset (1 deg grid, `results/spring_pins/folded_corner_onset.txt`): first contact is the bracket anchor's head washer against the GRIPPER at shoulder_lift 90 deg, elbow +95 deg (screw head at lift 91, outer washer 96-98, nut 99-100); at elbow 95 the gap is 27 mm at lift 75 and 18 mm at lift 80; at elbow 90 it is still 11 mm at lift 100. Lift -55..55: no contact (tightest part 5.1 mm, the arm-anchor head washer at -55). A soft limit shoulder_lift <= +75 deg is proposed in the issue linked from PR #298. Check by hand on the real arm at -55 deg (ASSEMBLY step 8).** |
| Printed spring anchors | 1 shoulder bracket + 1 upper arm with ear | **print** | `stl/springs/Rotation_Pitch_SO101_springpost.stl` (replaces the stock `Rotation_Pitch`) and `stl/long_arm/Upper_arm_SO101_plus140_spring.stl`; no screws or holes needed |
| Base plate | 1 | **bench alternative only (not the default hold-down): make** | 250 x 250 x 12 mm plywood (about 0.7 kg), cut by hand; pan axis 45 mm from the front edge (front edge 68 mm from the playing area, 17 mm clear of a 51 mm border); Baltic birch 12 mm, 12 x 12 in: https://www.amazon.com/12mm-Baltic-Birch-Plywood-Sheets/dp/B07NQQNS7B |
| BENCH ALTERNATIVE ONLY: hold-downs for the plate, **to a fixed, solid workbench top only**: **an M4 bolt from above with an O12 washer, through the bench top with a washer and nut below, or an M4 T-nut with the flange on the UNDERSIDE (>= 1 kN)**, one set in each of the 4 corners (20 mm in, O5.5 holes); alternative #10 x 50 mm screws with at least 30 mm thread (about 450 N, assumed); **never #8 x 45 screws, never a T-nut flange on top, clamps alone are not allowed** (stability study PR #66 and its red-team follow-up) | 4 sets | buy | capacities are assumptions; links in `README.md`; portable variant (18 mm sheet 720 x 800, 4 C-clamps at >= 200 N) in `README.md` |
| M5 x 30 bolts, M5 T-nuts (flange under the plate) and washers | 4 (one per capture-frame lug; 2 if you still use the base's own holes) | buy | to bolt the base through its two slots (**superseded: the printed base capture frame takes four M5 x 30 bolts through its lugs, see `ASSEMBLY.md` step 10**): https://www.amazon.com/Screws-Assortment-Stainless-Washers-Combination/dp/B0F3XV8NYZ |
| 12 V, 5 A or more DC supply, 5.5 x 2.1 mm, UL listed | **1** (the follower's) | check you have it | https://www.amazon.com/12V-5A-Universal-100-240V-Converter/dp/B0C464B3MH or https://www.amazon.com/100-240V-Supply-Adapter-Switching-5-5x2-1mm/dp/B014W2ZC68 |
| 12 V STS3215 1/345, 30 kg*cm (about 2.94 N*m stall) | the follower's 6 servos | **already owned** | the follower holds about 2.2 N*m static at the shoulder before the spring (1.09 with it); leader gears 1/345 on shoulder and elbow |
| 3-pin servo cables, length by the [cable length rule](BOM.md#cable-length-rule): stock hop cable + at least 160 mm (elbow and wrist-flex) | 2 + 1 spare (follower) | buy | **Waveshare 5264-3PIN servo cable for ST/SC/CF series (found by search 2026-11-24, listing not opened: check the size in the listing): mixed pack 3 x 300 mm + 3 x 900 mm https://www.amazon.com/clp/B0GVDFXF7Q ; 6 x 300 mm (only if the stock cable is 140 mm or shorter) https://www.amazon.com/dp/B0GVDPPF72 ; 6 x 900 mm (safe default; coil the slack) https://www.amazon.com/dp/B0GVDJGKYD.** (STS3215 uses a 3-pin Molex 5264-style 2.54 mm connector, GND / VCC / signal; generic RC extensions will not fit). Alternative: crimp 22 AWG pre-crimped cable, e.g. https://www.amazon.com/Keszoox-Connector-Assortment-Compatible-Pre-Crimped/dp/B0DCYYWZT7 (check length, housing and "same direction" first; not the 160 mm lead kits) |
| ~~ASA filament~~ | - | **DROPPED (user, 2026-11-20: PLA only on the X1C)** | the ASA link and the ASA purchase are withdrawn; `MATERIALS.md` keeps the study as history |
| **Cork-rubber non-slip sheet, 12 x 12 in** (under the base, mu >= 0.5; default C-clamp hold-down) | 1 pack | buy | https://www.amazon.com/clp/B0GYQSWPLL (Rockler adhesive-backed rubberized cork liners, 2-pack; found by search under that title, HTTP 200, but our fetch could not read the page afterwards: check title and thickness, any 2-3 mm cork-rubber sheet works) |
| **Two C-clamps** (owned by the user): jaw opening >= 60-75 mm, throat >= 45-50 mm | 2 | owned | default base hold-down with the printed shoes (`stl/cclamp_shoe/`, `docs/ANTI_TIP.md`); the stainless toe-clamp bar is the alternative |
| **Optional friction skin** (issue #131; not needed unless T12 shows the bare pads slip): silicone sheet 0.5 mm adhesive 12 x 12 in, or TPU 95A filament, or Plasti Dip | 1 | optional | https://www.amazon.com/dp/B071WLPKTF (0.5 mm silicone) / https://www.amazon.com/dp/B072JW1QZF (1 mm) / https://www.amazon.com/dp/B0FJ2BL43T (Bambu TPU 95A HF) / https://www.amazon.com/dp/B0093B541M (Plasti Dip): found by search, HTTP 200, page titles not readable by our fetch afterwards, check on arrival; details, thickness cost and friction estimates in `FINGERTIPS.md` section 7 |
| **PLA filament, 1.75 mm, 1 kg (the only material)**: Bambu Lab PLA | 1 spool, about 480 g for the packed plates in `PRINT_DAY.md` (links, bracket, shoes, mount, gauges, fingertips) plus failures; a second spool for reprints | **buy** | https://www.amazon.com/dp/B0C4GBJCSV (fetched 2026-11-18, resolves; stock not checked). Dry PLA; bring your own, Supernode's stock is not stated |
| PETG filament | - | **not used** | PLA only |

### Spring geometry (from #31; shoulder_lift axis at the origin, r forward, z up)

- **Base hook:** 110 mm behind and 40 mm above the axis, on the pan-rotating shoulder bracket (a post on the plywood would leave the arm plane when the arm pans). Printed as a strut from the bracket's rear flange (`stl/springs/`).
- **Arm hook:** 58 mm along the upper arm, 25 mm behind the plate centreline, on an ear on the back face of the -y rail; spring plane y = -18.3 mm (the middle of that rail).
- Both pins ride inside the arm's width; the spring path stays at least 7.6 mm from every arm collision geom for shoulder_lift -60..+60 deg (arm agent); our mesh check is in `VERIFY.md`.
- No spring on the leader (it stays stock).

## Two-piece (spliced) links: extra fasteners and pins (only if you print the split version, issues #60 and #67)

Per split link: **8 x M3 x 20 mm socket cap screws, 8 x M3 nylon-insert (nyloc) nuts and 8 x 3 mm steel dowel pins (the splice carries shear in bearing on the pins)**. The two follower links (upper arm and forearm) need **16 screws, 16 nyloc nuts and 16 dowel pins**; buy about 30 / 30 / 30 for spares and strip-outs.

| Item | Qty | Link | Notes |
| --- | --- | --- | --- |
| **3 mm steel dowel pins, 24 mm long, hardened, 100 pack** | 1 pack (16 needed) | https://www.amazon.com/Dowel-Through-Hardened-Finish-Quantity/dp/B07FMD9C2K | 24 mm = the rail depth (24.0 mm): the ends sit flush, so chamfer or file them smooth; the listing is titled "M3mm x 24mm Dowel Pins, Steel"; the pin must be a true 3.0 mm (h8/m6) |
| Alternative: 3 x 22 mm dowel pins (ends sit 1 mm inside), 304 stainless, 10 pcs per pack (buy 2) | 2 packs | https://www.amazon.com/uxcell-Stainless-Chamfered-Support-Elements/dp/B0BJ1GDK61 | softer than hardened steel; fine at the 25 N per pin of the hand calculation |
| **3.0 mm drill bit to ream the holes**, turned by hand in a pin vise | 1 | pin vise set with bits 0.8-3.0 mm: https://www.amazon.com/clp/B0GMC5VDKN ; or a 3-10 mm HSS bit set: https://www.amazon.com/Hymnorq-Metric-Titanium-Coated-Twist/dp/B0GV3WWT1Y | the printed hole is 2.85 mm; ream through plate, core and plate together after assembly |
| M3 x 20 mm socket head cap screws, 304 stainless, 100 pcs | 1 pack | https://www.amazon.com/Socket-Screw-Thread-stainless-100pcs/dp/B078CXM81F | alternative pack: https://www.amazon.com/M3x20mm-Stainless-Steel-Socket-Screws/dp/B00XP4PX46 |
| M3 nylon-insert (nyloc) nuts: kit of M3 cap screws, nyloc nuts, hex nuts and washers, 240 pcs | 1 kit | https://www.amazon.com/clp/B00R61A77C | check the kit has nyloc nuts of the normal 4 mm height |
| Hex key 2.5 mm | 1 | any set | for the M3 socket heads |

The clamp-bolt hole is 3.4 mm, the head counterbore 6.2 x 3 mm, the nut pocket 6.1 mm across flats x 4.2 mm, the dowel hole 2.85 mm printed (3.0 mm reamed). No washers under the nuts (the nuts seat in their pockets); do not substitute countersunk or button heads without checking the counterbore.
