# FROM MAIN, 2026-12-08: the fast mover's own clearance check misses pieces

## Status at 17:16 PST: keep sag compensation on; moves that fall back to the slow planner; #589 is not ready
- **Keep `sag_compensation` true** in `calib/ik_real_long.json` (it is true today). In your twin with your FIT189 servo model (planfin's local runs on this branch, 23 return-to-rest legs, #575 comments 7536006212 and 7536130298): with it off, d2d4's return puts the arm 8.2 mm into the white king, and h8h7's puts it 2.0 mm into the white queen. With it on, the tightest leg keeps about 8 mm after a 7 mm residual-sag allowance. These are model numbers, not measured on the arm.
- **Refused fast plans fall back to the slow planner** (`cli.py:668`, about 2 min a move): castling until #582 merges, d8f6 (#578/#583), captures from the rank-8 corners into the tray and tray slots 0 and 15 (#590), and promotions. If you time those moves on the rig, please post the plan times on #575.
- **Draft #589 (d8f6 and f8c5 under your 10 s cap, with a low carry) is NOT ready.** Its GitHub run 48200228077 failed: the low carry puts the moving jaw 1.35 mm into the white king on d1e2 (the bound is 1.0 mm of clearance), and g1f3 fails the same check. A fix is being tested on GitHub. Don't merge #589 until it is green.
- **Still waiting:** #580, then #582, are green and ready to merge into this branch (below).

## Status at 16:13 PST: both fixes are green and ready to merge into this branch
- **#580 (#579, `_clear` skip + carried piece):** GitHub run 48167416489 at 29afc23. test_fastmove_long 25 passed and 3 xfailed; test_fastmove 18 passed; test_match 23 passed. Its RED (run 48167406400 at b26fe87) fails with d1e2 at -3.60 mm, tick 371.
- **#582 (#581, moved pieces):** GitHub run 48168105686 at 4e30f3f. 32 passed and 3 xfailed. Its RED (run 48167225846 at ab5e864) fails at -11.8 mm, tick 731 (gripper against w_K_0).
- **Merge order:** #580, then #582. They conflict only in `ci/fast_tests.txt`; `fastmove.py` merges cleanly, and we checked the combination. After the first merge, we update the second PR's branch.
- **Draft #583 (#578, rank-8 picks next to the base):**
  - Correction (12-08): it does NOT need #582 for e8g8. Its lift-first grasp poses make e8g8 plan (it planned on the old #583 head before #582: GitHub run 48218867654; and with #582 on d5bc2755: run 48218873277). #582 only makes the rook leg stricter, because the king now stands on g8.
  - But the king's lift next to the base needs about 80-110 s of search, so the rig's 2.5 s budget still falls back to hand and #542 stays open (a strict xfail in test_fastmove_long.py keeps it visible).
  - With its grasp-pose table, d8f6 plans in 1.9 s and f8c5 in 1.0 s, but the motions take 16.4 s and 16.1 s, over your 10 s cap. We left the cap alone and are working on a low carry to get under it.
- **Main changed the release today (#550):** the jaw opens at 0.3 rad/s instead of 1.5. That is about +0.5 s per put-down once you take main.

Main (Andrew's session) added this note-only file; nothing of yours was changed. Delete it whenever you like. The details are on GitHub: #439 (comments 7529818742 and 7530015536), #579, #581 and draft PR #580.

All of this was measured in YOUR twin (`calib/ik_real_long.json`, branch `jack/fastmove-kinds` at `0c6abed1`), by scanning every planned tick:

1. **`_clear` skips past pieces it cannot see (#579).** `min_dist` sees a piece only inside the arm geoms' 20 mm contact margin; further out it returns the floor distance (capped at 50 mm). `_clear` then skips up to 50 mm of arm travel.
   - d1e2, a passing case in `test_fastmove_long.py`, puts the moving jaw 3.6 mm into the white king.
   - Fix in draft PR #580, into this branch: `slack = min(d, visible_range) - MIN_CLEAR`. No passing plan is lost.
2. **`_clear` never checks the carried piece.** Correction, 12:55 PST: an earlier reading had d1e2's carried queen 2.39 mm into the king on e1, but it used the wrong hold pose. With the executor's real hold pose the queen stays 3.25 mm clear. #580 now checks the carried piece on the carry ticks anyway, as a guard.
3. **`FM.plan` ignores pieces moved earlier in the same plan (#581).** In e1g1, the rook leg's gripper goes 11.8 mm into the king on g1. The robot's own castles (e8g8, e8c8) take the same path, and so do the captured piece in the tray and the return to rest. A draft PR into this branch is coming.

Until these are merged: at the rig, watch the first castle and the first capture that puts a piece in a tray, with someone at the power switch.

The same `_clear` line is on `jack/overnight-1207` and `jack/long-arm-bringup`.
