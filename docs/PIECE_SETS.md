# Realistic piece sets for the IK sim (issue #89)

Question: is the long-arm castling failure of `ik_chess` an artefact of the sim's oversized pieces (one Staunton mesh set scaled x1.84 to 57 mm squares: 116 mm king, 71 mm rook), or does it happen on real sets? This page has the dimensions (FIDE and 11 real sets with sources), how they are built into the sim, and the test results. Code: `ik_chess/ik_chess/piece_sets.py`, data `ik_chess/ik_chess/assets/piece_sets.json` (built by `ik_chess/scripts/build_piece_set_specs.py`), tests `ik_chess/scripts/piece_sets_test.py`, results `results/piece_sets/`, deck `results/piece_sets/feh/run.sh`.

## 1. FIDE C.02 (verified on handbook.fide.com)

Handbook C.02, "Chess Equipment without Electronic Components" (approved by the FIDE Council 11/12/2025, applied from 1 March 2026), and the previous "Standards of Chess Equipment" (approved 04/08/2022) say the same:

- 6.3.2 (2026) / 2.3 (2022): "Standard heights (with up to 10% variance allowed, if relative order is maintained) are:" King 95 mm, Queen 85 mm, Bishop 70 mm, Knight 60 mm, Rook 55 mm, Pawn 50 mm. 2022 wording: "The height of the pieces, in descending height order, is as follows: King – 9.5 cm, Queen – 8.5 cm, Bishop – 7 cm, Knight – 6 cm, Rook – 5.5 cm and Pawn – 5 cm ... These dimensions may differ by up to 10%".
- 6.3.3 (2026) / 2.4 (2022): "The base diameter of each piece should be between 40% and 50% of its total height." / "The diameter of a piece's base should measure 40-50% of its height."
- 3.3.1 (2026): "Each square on the board shall be the same in size and should measure between 5 and 6 centimetres per side." 3.3.2: "Four pawns must fit comfortably on a single square." (2022, 3.3: "The side of the square should measure 5-6 cm. Four pawns should fit on one square.")
- No numeric weights ("suitable weight for comfortable movement and secure placement").

Sources: https://handbook.fide.com/chapter/ChessEquipmentWithoutElectronicComponenets032026 and https://handbook.fide.com/chapter/StandardsOfChessEquipment2022 (read through a page-summarising fetch tool, so re-check the wording against the live page before quoting it in a paper). The old sim set: king 116 mm = 22% over the FIDE king, rook 71 mm = 29% over, pawn 63 mm = 25% over; each is outside the 10% tolerance.

## 2. The sets

Per piece type: height / base diameter in mm. "published" = from the vendor listing; ESTIMATED = from the stated method (for the US Chess, DGT, triple-weight and club sets only the king, and for the club set the pawn, is published: other heights are the FIDE nominal heights scaled by king height / 95 mm and bases come from the Chessbazaar 3.75 in table; Dubrovnik and Bauhaus base diameters and several heights are ESTIMATED as listed in the JSON). **Crown / widest-head widths are never published: every crown is ESTIMATED** by radially scaling the Staunton template with the published base. Masses: published only as set masses (DGT 800 g, Chess House DGT FIDE weighted 1128 g with a 53.9 g king, Chessbazaar 1200 / 940 / 1440 g); per-piece mass = set mass spread by solid volume, else a material density times the lathe volume (wood 0.8, plastic 0.45, weighted 1.1 g/cm3), all ESTIMATED. Vendor pages are cited for dimensions only (facts); no images or text were copied. Several vendor pages (US Chess Sales, Chess House, Royal Chess Mall, Wholesale Chess) returned 403/429 to the fetch tool, so their numbers come from search-result summaries and should be re-checked on the page before relying on a digit.

| set | square mm | K h/base | Q | R | B | N | P | mass (g) K/R/P | published vs ESTIMATED | source |
|---|---|---|---|---|---|---|---|---|---|---|
| `wood_war_admiral_44` | 57 | 112/44 | 100/41 | 71/37 | 87/38 | 84/38 | 65/32 | 58/53/25 | published: KQRBNP; ESTIMATED: - (+ crown width and, unless stated, mass) | [www.chessbazaar.com](https://www.chessbazaar.com/products/war-admiral-luxury-chess-pieces-4-4-king-handcrafted-staunton-design-in-ebony-wood-antiqued-boxwood) |
| `wood_classic_409` | 55 | 104/36 | 89/34 | 56/32 | 73/32 | 66/32 | 50/29 | 39/34/18 | published: KQRBNP; ESTIMATED: - (+ crown width and, unless stated, mass) | [www.chessbazaar.com](https://www.chessbazaar.com/the-classic-series-cone-shaped-chess-pieces-in-ebonized-boxwood-natural-boxwood-4-09-king.html) |
| `dubrovnik_380` | 57 | 97/41 | 86.4/39 | 55.9/35 | 76.2/35 | 71.1/35 | 48.3/33 | 49/28/16 | published: P; ESTIMATED: KQRBN (+ crown width and, unless stated, mass) | [royalchessmall.in](https://royalchessmall.in/products/1950s-fischer-dubrovnik-chess-pieces-only-set-antiqued-boxwood-3-8-king) |
| `uscf_regulation` | 57.15 | 95.25/38.1 | 85.2/36.1 | 55.1/33.1 | 70.2/33.1 | 60.2/33.1 | 50.1/30.1 | 33/29/15 | published: K; ESTIMATED: QRBNP (+ crown width and, unless stated, mass) | [www.uscfsales.com](https://www.uscfsales.com/) |
| `triple_weight_375` | 57.15 | 95.25/38.1 | 85.2/36.1 | 55.1/33.1 | 70.2/33.1 | 60.2/33.1 | 50.1/30.1 | 47/41/21 | published: K; ESTIMATED: QRBNP (+ crown width and, unless stated, mass) | [www.wholesalechess.com](https://www.wholesalechess.com/) |
| `fide_c02` | 55 | 95/42.8 | 85/38.2 | 55/24.8 | 70/31.5 | 60/27 | 50/22.5 | 30/12/6 | published: KQRBNP; ESTIMATED: - (+ crown width and, unless stated, mass) | [handbook.fide.com](https://handbook.fide.com/chapter/StandardsOfChessEquipment2022) |
| `dgt_plastic_95` | 55 | 95/42.5 | 85/36 | 55/33 | 70/33 | 60/33 | 50/30 | 40/28/15 | published: K; ESTIMATED: QRBNP (+ crown width and, unless stated, mass) | [www.digitalgametechnology.com](https://www.digitalgametechnology.com/) |
| `wood_championship_375` | 57 | 95/36 | 81/36 | 61/33 | 73/33 | 70/33 | 52/30 | 43/47/23 | published: KQRBNP; ESTIMATED: - (+ crown width and, unless stated, mass) | [www.chessbazaar.com](https://www.chessbazaar.com/the-championship-series-chess-pieces-in-ebonized-boxwood-3-75-king-with-board.html) |
| `dubrovnik_375` | 55 | 94/39 | 79/38 | 52/34 | 73/34 | 64/34 | 47/32 | 43/25/15 | published: KP; ESTIMATED: QRBN (+ crown width and, unless stated, mass) | [www.chessbazaar.com](https://www.chessbazaar.com/1950-reproduced-dubrovnik-bobby-fischer-chessmen-version-3-0-in-ebonized-box-wood-3-75-king.html) |
| `club_3in` | 44.45 | 76.2/31.75 | 68.2/28.9 | 44.1/26.5 | 56.1/26.5 | 48.1/26.5 | 38.1/24.1 | 8/6/3 | published: KP; ESTIMATED: QRBN (+ crown width and, unless stated, mass) | [www.chesshouse.com](https://www.chesshouse.com/products/3-plastic-standard-chess-pieces) |
| `bauhaus_2in` | 35 | 50/29 | 42/29 | 30/29 | 38/29 | 34/29 | 19/19 | 21/15/4 | published: KP; ESTIMATED: QRBN (+ crown width and, unless stated, mass) | [royalchessmall.com](https://royalchessmall.com/products/reproduced-1923-bauhaus-chess-pieces-only-set-bud-rosewood-boxwood-2-king) |

Not found: Lardy (no published dimensions), per-piece DGT/US Chess tables, any CC-licensed STL with a confirmed licence (Printables Dubrovnik mods exist, 214978 / 214964, licence page did not load; Zagreb on CGTrader is a paid custom licence), so no third-party STL is used. Shapes: the Staunton family uses the **CC0 Poly Haven chess set** meshes (https://polyhaven.com/a/chess_set, Riley Queen), warped per piece to the set's height and radial widths; Dubrovnik and Bauhaus are procedural lathe profiles (stylised, proportions ESTIMATED from photos, king cross omitted, Bauhaus cubes approximated by cylinders) and use the warped Staunton knight (a Dubrovnik knight is close, the Bauhaus knight is not). The square for each set is the vendor's recommendation where published, otherwise ESTIMATED (FIDE 55 mm, 57.15 mm = 2.25 in from the US Chess guide).

## 3. How they enter the sim

- `piece_sets.py` registers every set in `geometry.PIECE_SETS` (planner native units = real size / (square / 30.9 mm)) and pins its real king height in `geometry.SET_KING_HEIGHT` (hook from the IK agent's `register_piece_set`), so `layout_for(square, arm, piece_set=name)` never rescales it. Two three-line hooks in `pieces.write_meshes` (profile slice height `dz` = 4 mm instead of 5 mm x scale; warped visual and knight slab hulls via `apply_meshes`; cache invalidated by a spec hash). Existing styles untouched.
- `piece_sets.layout_for_set(name, arm="long", square_mm=None)`: matching board, long arm pan axis at `robot.arms.layout.recommended_gap(border)` (100 mm at the 25 mm border), two robots.
- Collision: a ladder of convex frusta every 4 mm of height (real waist, bulbs and crown), the knight = convex hulls of 4 mm slabs of the warped mesh. Friction 0.6 (unchanged). Mass as above (weighted sets are about 2x a hollow plastic set).
- Metrology ground truth: `piece_sets.ground_truth(name)` / `export_ground_truth(path)` return per piece height, base and max diameter, slice radii (dz), mass and PUBLISHED/ESTIMATED status. Rendering: all sets render in the overhead, diag and wrist cameras (deck slide 04).

## 4. Tests (long arm `ext:140,150`, two robots, 25 mm border, recommended gap 100 mm, oracle poses)

- **Castling**: O-O and O-O-O for both colours in FIDE order (king first, then the rook over it) on four tight cases: ply 17 of the AlphaZero game (`rn1qkb1r/pb1p1ppp/1p6/2pn4/8/5NP1/PPQ1PPBP/RNB1K2R w`: bishop g2, knight f3 beside the king) and its colour mirror, and a position with a queen on e2 and a bishop on d2 beside the king for O-O-O (both colours). Seed 7 (piece placement jitter 10%), plus seeds 1-3 on several sets, plus the open-board FEN in pass 1.
- **Static grasp margins** (planning only): for every start square of ranks 1, 2, 7, 8 the planner's best grasp, its clearance, and the clearance of the whole descent to everything except the target piece (nbr); and the rook grasp next to the castled king (king moved to g1/c1).
- Planner commit: `ik-chess` at `f70b39f7` (detached worktree `chess-bot-sets-old` at `df6261b8`, this branch's pre-rebase commit) for all numbers below; an 8-run re-check on the later `ik-chess` head (`39cc9f1a`, with the 95 mm king cap and the stricter "no blind descent") gave the same outcome in every case (`results/piece_sets/newhead/`).

### Results per set and board

| set | square mm | king mm | castle runs ok | failures (case, seed: phase) | rook-grasp clearance next to castled king (mm) | grasp sweep ok | min sweep clr mm (piece, limiting part) |
|---|---|---|---|---|---|---|---|
| polyhaven_staunton@57 | 57 | 116 | 9/10 | G17_W_O-O s2: travel_to_clock | 1.84..1.99 | 32/32 | 0.99 (w_K_0, r1_gripper) |
| polyhaven_staunton@55 | 55 | 112 | 0/0 (+1 home-fail) | - | -..- | 0/0 |  |
| wood_war_admiral_44 | 57 | 112 | 9/10 | G17_B_O-O s3: travel_to_clock | 2.22..2.23 | 32/32 | 1.61 (w_Q_0, r1_gripper) |
| wood_classic_409 | 55 | 104 | 2/2 (+2 home-fail) | - | 2.58..2.64 | 32/32 | 0.85 (w_Q_0, r1_gripper) |
| wood_classic_409 | 57 | 104 | 1/2 | G17_B_O-O s7: travel_to_clock | 2.64..2.65 | 0/0 |  |
| dubrovnik_380 | 57 | 97 | 8/10 | G17_B_O-O s7: travel_to_clock; G17_B_O-O s3: travel_to_clock | 2.42..2.48 | 32/32 | 1.58 (w_K_0, r1_gripper) |
| triple_weight_375 | 57.15 | 95 | 3/4 | G17_B_O-O s7: travel_to_clock | 2.63..2.64 | 32/32 | 1.09 (b_Q_0, r0_gripper) |
| uscf_regulation | 57.15 | 95 | 9/10 | G17_B_O-O s7: travel_to_clock | 2.63..2.64 | 32/32 | 1.09 (b_Q_0, r0_gripper) |
| dgt_plastic_95 | 55 | 95 | 2/2 (+2 home-fail) | - | 2.62..2.63 | 32/32 | 1.11 (w_Q_0, r1_gripper) |
| dgt_plastic_95 | 57 | 95 | 2/2 | - | 2.62..2.62 | 0/0 |  |
| fide_c02 | 55 | 95 | 5/5 (+2 home-fail) | - | 2.64..2.75 | 32/32 | 0.97 (w_Q_0, r1_gripper) |
| fide_c02 | 57 | 95 | 1/2 | G17_B_O-O s7: travel_to_clock | 2.71..2.73 | 0/0 |  |
| wood_championship_375 | 57 | 95 | 7/7 | - | 2.17..2.25 | 32/32 | 1.16 (w_B_0, r1_gripper) |
| dubrovnik_375 | 55 | 94 | 2/2 (+2 home-fail) | - | 2.74..2.76 | 32/32 | 1.75 (w_K_0, r1_gripper) |
| dubrovnik_375 | 57 | 94 | 2/2 | - | 2.71..2.74 | 0/0 |  |
| club_3in | 44.45 | 76 | 4/4 | - | 2.1..2.11 | 32/32 | 1.18 (w_Q_0, r1_gripper) |
| polyhaven_staunton@30.9 | 30.9 | 63 | 0/0 | - | -..- | 32/32 | 1.35 (w_R_0, r1_gripper) |
| bauhaus_2in | 35 | 50 | 0/2 (+2 home-fail) | G17_W_O-O s7: knock; X_W_O-O-O s7: plan_place | 3.0..3.01 | 32/32 | 0.85 (b_Q_0, r0_gripper) |

`castle runs ok`: successful / executed runs; `home-fail` = the black arm (robot 0) could not leave home (see below), not counted. Raw runs: `results/piece_sets/test_*.json`, `static_*.json`; first pass (open FEN, before the ready-pose workaround): `first_pass/`.

### Findings

1. **The king-crown collision at the final grasp is not real for any set.** The static grasp sweep is 32/32 for all 12 set/board combinations and the rook grasp beside the castled king has 3.4 mm or more to the king (nothing within the contact margin for most sets) for every set from a 50 mm to the 116 mm king; a king-height sweep from 85 to 146 mm (`king_sweep.json`, FIDE proportions, 57 mm board) never gets the gripper within 10 mm of the crown during the descent. The tightest neighbour in the 32-square sweep is 1.1-9 mm (usually the queen next to the king, or the gripper housing against a neighbouring knight at h1 for the 116 mm set, 2.6 mm).
2. **The oversized king costs planner effort, not feasibility.** Over 76 castling executions (66 ok) the median wall time of one castling move is 318 s for the old 116 mm set, 218 s for the 112 mm War Admiral, 316 s and 250 s for the two Dubrovnik sets (wide round crown at 94-97 mm), against 59-114 s for the other Staunton sets (76-104 mm kings) (wall time includes machine contention: treat the ratio, about 3-5x, as indicative). The routes the planner rejects before it finds a clear one penetrate 2-6 mm for those sets (deepest -4.7 mm at 116, -2.2 mm at 112, -3.4 mm Dubrovnik 97) against -0.1 to -0.8 mm for most 95 mm Staunton kings (exceptions: -5.8 and -5.9 mm in the failing runs of the US Chess / triple-weight sets). That is the jaw-housing-vs-crown interference of the debug log (`w_K_0_c10..c12` vs the moving jaw), found by the route search at the cost of time; with the 116 mm king the margin is also what makes the game-state failure (0.1-9 mm short) possible.
3. **The hard failure I could reproduce is not the crown**: 8 of 76 runs fail with `travel_to_clock: IK fail` after the rook has been placed (the arm cannot plan a transport to the clock from the pose at which it released the rook; every via route is an IK failure). It happens at every king height (116: 1/10, 112: 1/10, 97: 2/10, 95.25: 1/10 and 1/4, 104 and 95 mm at the 57 mm board: 1/2 each), mostly for the black arm (robot 0, nearest to its base), i.e. it is a reach problem near the base, not a piece-size problem. Bauhaus (50 mm king on a 35 mm board) fails 0/2 (knight knocked, no clear approach): 35 mm squares are too small for the long arm's jaws.
4. **55 mm boards: the black arm cannot leave home.** On 55 mm squares (FIDE, DGT, Dubrovnik 375, Classic 409 and even the old set at 55) `leave_home` fails with "no collision-free path home->ready" for robot 0 (the ready pose is computed from the king height; I also forced the old 116 mm hover, no change); it works at 57, 57.15, 44.45 mm. For the tests those sets were re-run at 57 mm with their real piece sizes (`--square-mm 57`: still inside the FIDE 5-6 cm range). Someone should look at this: a 55 mm FIDE-minimum-ish board is a realistic board.
5. **What I could not reproduce**: the ply-17 failure of the actual game (jaw housing vs king crown, 0.1-9 mm short, during `travel_to_pick` of the rook). From the fresh ply-17 position (and three other tight cases) with the same layout, the old set gives 9 ok in 10 executions. The failing state depends on the 16 earlier plies (placement errors of a few mm around g1, knights' yaw, wrist-camera adjustments), which I could not replay (the saved `az95.state.pkl` of the IK agent is ply 29 of another run). So the verdict on the cause is "consistent with oversize (the 116 mm king and wide crowns multiply the rejected-route penetration and the search time) but not shown as the only cause"; with 95 mm Staunton kings the rejected routes mostly penetrate only 0.1-0.8 mm, but the two 95.25 mm US Chess / triple-weight sets did have a failing black-arm run at -5.8/-5.9 mm (an end-of-move IK failure, not the crown), so a crown collision on a 95 mm king cannot be excluded either.

### Caveats

- Oracle poses (no vision), one jitter seed per case unless noted: a rate like 8/76 has wide error bars.
- Crown widths, most per-piece masses and several heights are ESTIMATED (above). The Dubrovnik/Bauhaus shapes are crude; their knights are Staunton knights.
- The limiting part listed in pass 1 (`limiting` in the sweep) includes the target piece (gripper vs the piece being grasped, about 1-2 mm by construction); use `nbr_mm`, `nbr_arm`, `nbr_piece` for neighbours.
- Wall times depend on machine load. The pass-2 and supplementary runs ran on the same planner commit; pass 1 (`first_pass/`) used a layout without the ready-pose workaround and is kept for the record.

## 5. Reproduce

```
python ik_chess/scripts/piece_sets_test.py fide_c02 G17_W_O-O --castle-only [--seed N] [--square-mm 57]
python ik_chess/scripts/piece_sets_test.py uscf_regulation --static
python ik_chess/scripts/piece_sets_report.py ; python ik_chess/scripts/make_piece_sets_deck.py ; sh results/piece_sets/feh/run.sh
MUJOCO_GL=egl python ik_chess/scripts/render_piece_sets.py results/piece_sets/renders
```
(everything through `dibs submit`). Baselines use `polyhaven_staunton@57` (the old x1.84 set; the IK head now caps king height at 95 mm by default, the baseline here forces the old scale).
