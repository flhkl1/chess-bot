# FROM MAIN, 2026-12-08: the fast mover's own clearance check misses pieces

Main (Andrew's session) added this note-only file; nothing of yours was changed. Delete it whenever you like. The details are on GitHub: #439 (comments 7529818742 and 7530015536), #579, #581 and draft PR #580.

All of this was measured in YOUR twin (`calib/ik_real_long.json`, branch `jack/fastmove-kinds` at `0c6abed1`), by scanning every planned tick:

1. **`_clear` skips past pieces it cannot see (#579).** `min_dist` sees a piece only inside the arm geoms' 20 mm contact margin; further out it returns the floor distance (capped at 50 mm). `_clear` then skips up to 50 mm of arm travel.
   - d1e2, a passing case in `test_fastmove_long.py`, puts the moving jaw 3.6 mm into the white king.
   - Fix in draft PR #580, into this branch: `slack = min(d, visible_range) - MIN_CLEAR`. No passing plan is lost.
2. **`_clear` never checks the carried piece.** Correction, 12:55 PST: an earlier reading had d1e2's carried queen 2.39 mm into the king on e1, but it used the wrong hold pose. With the executor's real hold pose the queen stays 3.25 mm clear. #580 now checks the carried piece on the carry ticks anyway, as a guard.
3. **`FM.plan` ignores pieces moved earlier in the same plan (#581).** In e1g1, the rook leg's gripper goes 11.8 mm into the king on g1. The robot's own castles (e8g8, e8c8) take the same path, and so do the captured piece in the tray and the return to rest. A draft PR into this branch is coming.

Until these are merged: at the rig, watch the first castle and the first capture that puts a piece in a tray, with someone at the power switch.

The same `_clear` line is on `jack/overnight-1207` and `jack/long-arm-bringup`.
