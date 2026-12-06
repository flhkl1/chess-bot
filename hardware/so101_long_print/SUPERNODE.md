# Printing at Supernode (246 Cory Hall)

Researched 2026-11-17 from Supernode's own site. **Confirmed** = stated on the page; **Not stated** = we could not find it, so ask.

## What is confirmed

| Topic | What the site says | Source |
| --- | --- | --- |
| Where | Chenming Hu Innovation Lab, **246 Cory Hall**. A "24/7 open-access student hackerspace for the UC Berkeley community", run by student volunteers with EECS and Berkeley IEEE. | [supernode.berkeley.edu](https://supernode.berkeley.edu) |
| Cost | Equipment is "free to use to anybody in the UC Berkeley community". | [About](https://supernode.berkeley.edu/about) |
| Access | Any student or affiliate with a CalNet ID can get trained and get 24/7 keycard access to Cory Hall and Supernode. Steps: enrol in the Supernode bCourses course ([enrol link](https://bcourses.berkeley.edu/enroll/CB6KLT)), follow the lab-member steps ([bCourses](https://bcourses.berkeley.edu/courses/1507589)), attend the in-person safety training. | [About, access and membership](https://supernode.berkeley.edu/about/#access-and-membership) |
| Printer 1 | **Bambu Lab X1 Carbon**: "high speed FDM 3D printer", hardened-steel **0.4 mm nozzle**, **textured PEI** plate, fully enclosed, **AMS** (up to 4 materials). | [Equipment](https://supernode.berkeley.edu/equipment/) |
| Printer 2 | **Prusa i3 MK3S+**: "general purpose FDM 3D printer", brass **0.4 mm nozzle**, textured or smooth PEI plate. | [Equipment](https://supernode.berkeley.edu/equipment/) |
| Training | "Please be sure to attend a fabrication training and read the documentation before using." Fabrication admins can help. Guides: bCourses quick-start modules, manufacturer docs. A Fabrication PC (log in with CalNet) has software to get started. | [Equipment](https://supernode.berkeley.edu/equipment/) |
| Leaving things | "Students and student groups are not allowed to leave projects on tables overnight." Two community boxes and rentable lockers exist (scan the QR code on a locker); policy at [/storage/](https://supernode.berkeley.edu/storage/). | [About](https://supernode.berkeley.edu/about) |
| Contact | supernode@lists.berkeley.edu; GitHub [ucb-supernode](https://github.com/ucb-supernode). | [Home](https://supernode.berkeley.edu) |

The Cory Student Workshop (power and hand tools) is a separate space that needs separate EECS training
([details](https://sites.google.com/berkeley.edu/csw)). You do not need it for printing.

## Not stated (could not confirm; ask in the email below or at training)

- Which **filament** is stocked, if any, and whether it is free. **Plan to bring your own PLA** (one 1 kg spool is plenty: the whole must-print list is ~200 g).
- Whether prints must be **booked or queued**, how many hours a print may run, and whether you may **leave a print unattended** (the "nothing on tables overnight" rule suggests no; with 24/7 access you can stay with it or come back).
- The slicer and printer-profile setup on the Fabrication PC (bring the STLs and `slicer/` 3MFs on a USB stick; the PC is the only confirmed machine).
- Whether the printers are on a network or SD/USB only. Bambu X1C normally takes a file from the Bambu Studio / Orca on the PC (LAN/cloud) or from an SD card; MK3S+ takes a G-code file on an SD card.
- Whether the MK3S+ has a 0.4 mm brass nozzle only (yes per the site) and the plate is textured or smooth that day.

Draft email (send before the first trip; it is also useful to ask for the training dates):

> Subject: 3D printing a robot arm (~6 h on the X1C), training and filament
>
> Hi Supernode team, I am a Berkeley student (CalNet ID ...). I would like to print two long PLA parts (about 3 h each on the Bambu X1C, 80 g each) and a few small ones for a robot arm project. (1) When is the next fabrication training? (2) Is PLA filament available, or should I bring my own? (3) Do I need to book the printer, and may I leave a print running while I wait nearby? Thanks!

## Which printer to use

**Use the Bambu X1 Carbon for the long links.** From our OrcaSlicer 2.5.1 estimates (0.2 mm, 4 walls, 20% gyroid, supports; see `slicer/estimates.json`):

| Plate | X1C | MK3S+ |
| --- | --- | --- |
| upper arm +150 mm with spring ear (one plate) | **5 h 19 m, 157 g** | does not fit (Orca refuses; arm agent: limit about 262 mm) |
| forearm +150 mm (one plate) | **3 h 27 m, 103 g** does not fit (arm agent: limit about 262 mm; Orca arranged it)
| shoulder bracket with spring strut | **3 h 28 m, 80 g** | 8 h 15 m, 76 g |
| fit gauges | 23 m | 1 h 07 m |
| wrist camera mount (optional spare) | 31 m | 1 h 17 m |

**The one-piece long links do not fit the MK3S+; the two-piece links (`stl/split/`, README "Two-piece links") do, straight, with a 10 mm margin** (upper arm A 6 h 12 m, B 8 h 03 m, plates 2 h 35 m; forearm A 5 h 05 m, B 4 h 40 m, plates 1 h 55 m on the MK3S+, Orca estimates; splice with 8 dowel pins per link, issue #67). The MK3S+ (250 x 210 mm bed) is **not** a fallback for the one-piece 282 mm upper arm: Orca cannot fit it. It can print the shoulder bracket, slowly (the forearm only per Orca's arrangement; the arm agent's geometric limit is about 262 mm), and overnight-long prints do not fit the "nothing left overnight" rule.
These are OrcaSlicer's estimates, not the printers' own; expect the real time to differ (we did not measure), most of all on the MK3S+.

## Settings for the common candidates

The same table applies if Supernode's machines are different from the above, or you print elsewhere (see `PRINT_SETTINGS.md` for the full list).

| Printer | Bed | Profile to start from | Notes |
| --- | --- | --- | --- |
| Bambu Lab X1C (Supernode) | 256 x 256 x 256 | "Bambu Lab X1 Carbon 0.4 nozzle", 0.20 mm Standard, filament "Bambu PLA Basic" or "Generic PLA" | open the enclosure door or remove the lid for PLA so the chamber stays cool; textured PEI needs no glue |
| Prusa MK3S+ (Supernode) | 250 x 210 x 210 | "Original Prusa i3 MK3S & MK3S+ 0.4 nozzle", 0.20 mm QUALITY, filament "Prusament PLA" or "Generic PLA" | put the long links diagonally if needed; glue stick on smooth sheets |
| Prusa MK4 / MK4S | 250 x 210 x 220 | 0.20 mm | as MK3S+ but faster |
| Bambu Lab P1S / P1P | 256 x 256 x 256 | like the X1C | no AMS needed |
| Bambu Lab A1 mini | 180 x 180 x 180 | **too small** for the links (281-282 mm) | upstream's A1 mini plate is only for the stock parts |
