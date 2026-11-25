# Overhead capture protocol (phone, about 1 hour)

**NOT PLANNED (user decision 2026-11-24): the reader warns on too-steep views instead.** Kept only in case the decision changes.

Why: online sources give almost no straight-down boards. Of 45 human-labelled online boards only 2 are at 75 degrees or more, and 33 videos/Commons probes found 0 more. percep-model wants at least 40 boards from at least 15 different sets at 75-90 degrees. A phone and a few borrowed sets get that in about an hour.

## What to shoot
- **Sets**: 15 different physical sets or boards (borrow from friends, club, dorm, thrift store; wood, plastic, vinyl roll-up, travel magnetic, glass, mini). At least 8 should look unlike our rig (different piece style, board colours).
- **Per set**: 3 positions x 1 light each, or fewer positions with more lights. Target 40-60 boards in total, never 2 identical positions.
- **Angle**: phone held flat and straight above the board, 75-90 degrees (screen parallel to the board), 40-70 cm up. The whole board, all four corners, must be in frame and fill 60-80% of the picture. For 1 set in 5, also shoot one frame at 60-75 degrees.
- **Light** (spread across the sets, at least 8 boards in the first three): dim room lamp; warm bulb; one harsh side light with long shadows; bright window behind the board (backlit); overhead glare or reflection on glossy pieces; normal daylight as the control. Do not use flash.
- **Piece density**: about 1/3 opening (about 30 pieces), 1/3 middlegame (14-22), 1/3 endgame (4-10). Always include several positions with queens, kings and bishops next to each other, and bishops/knights/pawns together (our reader confuses these).
- **Privacy**: no hands, faces, or screens in frame.

## Files
- Name: `YYYYMMDD_<setname>_<light>_<nn>.jpg` (for example `20261125_woodclub_dim_03.jpg`); `setname` is one word per physical set, same word for every shot of that set; `light` is one of `dim warm side back glare day`.
- Do not edit, crop or filter. Keep the phone's original JPEG/HEIC.
- Drop all files into Drive `Pathfinder:chess_data/inbox/overhead/`. Also add one line per set to `inbox/overhead/SETS.txt`: `setname, who owns it, OK to use on the internet? (yes/no)`. If you tell us the licence is "ours/own work", it goes in the repo manifest as such.

## What we label, and what you do
- We run our pre-labeller on every photo (finds the board corners and the pieces) and discard bad shots automatically. Labels never use chess rules or legality.
- You confirm in the data annotator (`tools/label_ui`): each board arrives pre-filled; press Shift+A to accept if correct, otherwise click the wrong squares and set the piece (Shift+G if the board is bad). About 20-60 seconds a board, so 45 boards is 20-40 minutes in batches of 15.
- Confirmed boards become `label_source=human`; unconfirmed boards are not used for tuning. The held-out test split is chosen by set, so every set goes entirely in train or entirely in test.

## What you need to decide
1. Go / no-go for the 1 hour of shooting (or hand it to a teammate).
2. Which sets you can borrow.
3. 20-40 minutes for the confirmation batches afterward.
