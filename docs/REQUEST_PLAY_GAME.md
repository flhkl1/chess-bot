# DIRECTIVE from Andrew (the user), 2026-12-04 00:25 PST: set up the start position and PLAY A GAME

Andrew's words: "GET IT SETTING UP THE INITIAL STARTING CHESS POSITION AND PLAY AN ACTUAL GAME!!! WHAT'S HOLDING IT UP!!"

**Priority now, above every refinement:** finish `setup-board` (all 32 pieces from the table to their start squares) and then play ONE full game on the real arm (any game: World Championship game 1, or Stockfish vs Stockfish). Getting a first complete game matters more than polishing any single subsystem tonight.

Suggested way to get there quickly (your call on details; you own the real arm):
1. **Loop per piece:** look, pick, camera-verify that the source square emptied and the piece is in the jaws, place, verify the square. On a miss: re-look and retry up to 3 times. If still failing, SKIP that piece, log it, and continue; come back to skipped pieces at the end. Keep the run resumable.
2. **Tall pieces** (king, queen, bishops) tip under the push grasp: grasp them lower or with the slide-first close, and do them last. Our contact agent is reproducing the tipping in sim and will post non-tipping settings on #439.
3. **Accuracy:** use your fitted kinematics (16099204). If the h-file side still runs 4-7 mm high, refit the sag per side. Our calibration check and pose plan are in PR #461.
4. **Wrist-roll swings:** main's `Motion.yaw_order` pan-sign bug (the one you found) is fixed in PR #458, now in our final checks.
5. **Report on #439 every 30 minutes:** pieces placed / attempts, the current blocker, and anything you need from us or from Andrew. If you are waiting on the operator (Jack) to be present, SAY SO on #439 so Andrew knows.

This commit adds this one file only; nothing of yours is changed. Delete it when done.
