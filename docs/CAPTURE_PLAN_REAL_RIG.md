# Capture plan: our own rig as a data source (draft for the user, 2026-11-23)

**Why.** Every online source tops out at about 1.5-2x our 71 look clusters (actual counts, #59). The target domain is our rig (overhead about 57 deg, diagonal, wrist) in bad light, and nothing online matches it. Rig captures are the only route that scales, but time is the limit (see "What this buys").

**Rules that stay fixed.** Real pixels only. No legality assumptions: illegal positions are welcome. Pieces are absolute real sizes, so every set must fit the rig's 27.25 mm squares and the gripper (check `calib/piece_profiles.json` before using a set). Nothing is bought or printed without your approval; the lists below are suggestions.

## 1. A "look" and what to vary
A look = set x board x lamp setup. Vary all three; boards from one sitting are correlated.

**Sets (5-6, cheap, visibly different).** Small travel/magnetic-size pieces fit 27 mm squares best.
1. Plain plastic travel set, white/black (baseline).
2. Wooden travel set, natural vs dark stain (low colour contrast).
3. Magnetic flat-topped travel set (very different silhouettes: tall-piece pairs Q/K, B/P get hard).
4. Clear/frosted acrylic or glass-look set (see-through pieces, strong reflections).
5. A coloured set (red/blue or green/cream) like the LeRobot homes that fooled the reader.
6. A novelty or non-Staunton set (stylised knights/kings), only if it still fits the gripper.

**Boards (3-4).** Our folding board (baseline); a roll-up vinyl mat (green/cream, glossy); a printed paper or cloth board (matte); a low-contrast board (tan/brown or grey/white). Print or buy at the board's absolute square size, never scaled.

**Lamp setups (6 per set/board, one per "session").**
1. Normal room light (baseline, once).
2. Dim room (about 5-20 lux at the board), one lamp.
3. Single desk lamp from the side: hard shadows.
4. Lamp low and behind the board: backlight/glare.
5. Warm bulb (about 2700 K) only; 6. cool LED (about 6500 K) only.
7. Coloured bulb (red or blue smart bulb) or a window with direct sun; add as time allows.
Lock camera exposure/white balance as in the percep-probe procedure, note lamp and lux (phone app) per session, and change the lamp every 10 boards.

## 2. Labels (`label_source: placement_log`)
Percep-probe has two capture modes (their PR #175 procedure):
- **Mode B (robot moves, labels from the log): 10.2 boards/h at 20 moves per board.** Hand-set a known starting layout once per session (type it into the session sheet), the robot then plays moves/relocations, the placement log gives the position after each. Labels = start + log. A dropped piece makes the log lie, so each board is checked by occupancy agreement with the reader (62/64 floor) and 10% are audited in label_ui (all 64 squares). Failures are kept as a count.
- **Mode A (human scrambles, labels by you): 17.3 boards/h of robot time**, but you scramble (about 1 min) and label_ui-confirm every square. Use it where variety matters more than your time.
Prefer Mode B for volume, Mode A for the gate (below).

## 3. Counts and expected yield (from percep-probe's throughput)
Per look: 10 boards (one lamp block) = about 1 h in Mode B (10.2/h) or 35 min of robot time in Mode A, plus 5-10 min to change lamp or set. Rule of thumb: **1-1.5 looks per hour, about 10-12 looks per 8-hour day** at 10 boards per look; 5 boards per look doubles the looks and halves the per-look evidence.
A 4-day campaign (2 sets/day, 3 lamp setups each, plus board swaps) is about 40-60 looks and 400-600 boards.
**What this buys, honestly.** 50 looks on top of today's actual total (about 50 new from online sources) takes us from 71 to about 170, 2.4x. The 10x target (about 710) would need about 600 looks, i.e. 400+ rig hours, which is not realistic. What rig captures buy that nothing else does is matched domain, bad light, and a clean gate. Report progress in looks, rows of non-normal light and queens/kings/bishops covered, as in `dataset/DATA_CARD.md`.

## 4. Held-out gate set (split by session, never by frame)
- **Session id = set + board + lamp + day.** No session appears in both train and gate.
- Reserve whole sessions: at least 2 sets x 2 boards that never appear in training, in the dim, backlit, warm/cool and coloured lamp setups (items 2-7 above), 200-300 boards in total (percep-probe's 72 boards gives a 95% bound, 367 gives 99%; each observed shared error about doubles the count).
- Gate boards: **human-confirmed on all 64 squares** (accept_all not counted) for a sample of every session, plus Mode B log labels cross-checked by reader occupancy. Boards that look like reader failures are never deleted.
- Everything else (mode B volume, other sessions) goes to training with `label_source: placement_log`; it is excluded from the gate.
- Hold the first session of each new set back until the set's second session exists, so a set is entirely train or entirely gate.

## 5. Order of work at the robot
(1) Arm smoke test #177 passes (percep-probe), calibration current, cameras locked. (2) Session sheet: set, board, lamp, lux, day. (3) One lamp block of 10 boards. (4) Change lamp, repeat; after the lamp series swap the set or board. (5) End of day: upload frames to Drive (`images/rig_capture/<session>/`), manifests to `dataset/manifests/`, post counts on #59.

## 6. Failure modes to reproduce on the rig (percep-model, 2026-11-24)

From the per-mode failure gallery on the 45 human-labelled boards (288 wrong squares of 2,839) and on Fenit/ChessQ (897 of 21,056): the reader's errors are mostly piece TYPE, so each capture session should include these conditions, with the placement log as the label:
- **pawn read as bishop** (60 of 288; 6.2% of pawns on Fenit/ChessQ, 11.5% on the human-45): pawns of every set we own, on every square, from the overhead and the diagonal camera, at the lowest and highest lamp levels; include pawns next to bishops and next to rooks.
- **queen / king / bishop mix-ups** (52 of 288; 12.5% of true Q/K/B on Fenit/ChessQ): one board per set with Q, K and B on adjacent files and on the far ranks, in the opening and in endgame positions (the position need not be legal; illegal sets are in scope).
- **other type errors** (131 of 288): pawn/rook (P>R 17, p>r 15), bishop/pawn, rook/queen and knight confusions; seen on LaCrosse (64), CC (49) and LeRobot (18) boards. The errors sit on LARGE crops (94 of 131 at >= 60 px per square), so small pixel size is not the cause; the cause may be small magnetic/travel sets, close-up and oblique views, which the pixel count does not show: collect those sets deliberately and measure.
- **colour**: one board per colour pairing we can get (orange or red against black, brown against cream, two greys), because the reader's colour fails on a set whose 'white' is darker than it has seen.
- **glare and low light**: lamp at a low angle, dim, and mixed warm/cool, for the sets above.
Per condition, enough boards to bound the shared-error floor f (shared_error.py): the gate needs about 4,600 paired squares for 95%/board and about 23,500 for 99%/board with zero shared errors, so plan on 72 and 367 full boards respectively, spread over several sessions, sets and lamps.
