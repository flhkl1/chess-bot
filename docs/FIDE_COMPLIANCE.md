# FIDE compliance of the IK chess robot (issue #81, PR #82)

The robot must obey the FIDE Laws of Chess in how it physically handles pieces and the clock, not only in which moves it plays.
Source: **FIDE Laws of Chess taking effect from 1 January 2023** (adopted by the FIDE General Assembly 07/08/2022), https://handbook.fide.com/chapter/E012023.
It is the newest edition listed in the FIDE handbook (checked 2026-11-18). Quotes in the appendix are copied verbatim from that page (including the
source's own typo "Dispaced pieces" in 7.4).

**The user's rule is right.** Art. 3.8.2: castling is a move "of the king and either rook ... counting as a single move of the king and executed as
follows: the king is transferred from its original square two squares towards the rook on its original square, then that rook is transferred to
the square the king has just crossed." Art. 4.7.2: the move is made "when the player's hand has released the rook on the square previously crossed
by the king". King first, rook second and last. (Art. 4.4.1/4.4.2 add the touch rules: touching king then rook means castling; deliberately touching
the rook first forbids castling that move.)

Numbering notes (the Laws differ from what one might assume): promotion handling is 3.7.3.3-3.7.3.5, 4.4.4 and 4.6 (4.5 is "none of the touched
pieces can be moved: any legal move"); en passant is 3.7.3.1-3.7.3.2; 7.3 is *colours reversed*, displaced pieces are 7.4 (and 7.6);
hovering and "same hand" are both 6.2.3; 7.5.4 makes a move with two hands plus a clock press an illegal move; 4.2.2 treats any contact other
than "clearly accidental" as intent (the arbiter is strict: any contact with a piece that is not part of the move is a violation).

## The arbiter (`ik_chess/arbiter.py`, tests `ik_chess/tests/test_arbiter.py`, `test_referee.py`)
```
python -m ik_chess.arbiter demos/x.trace.npz [--log demos/x_log.json]      # exit 1 on any violation
python -m ik_chess.arbiter --log-only results/ik_chess/eval/x.jsonl         # timeline-only checks
```
Two layers. (A) `check_ply(PlyMeta, events)` is pure logic over the planner's events (`grasp`, `release`, `press`, `adjust`, `announce`, `displaced`, `restore`; each
`dict(type, frame, t, arm, piece, sq, text, attempt)`, stored in `_log.json` and in the trace npz `events`). (B) `audit_trace` replays the trace in MuJoCo frame by frame:
arm-piece contacts, piece displacement and tilt, clock button depth, gripper TCP versus the clock; it derives grasp/release/press from contacts when a trace has no events,
and audits the retry attempts the planner keeps (`aborted`, `aborted_q`). `ik_chess/referee.py` implements Art. 7.5 for human-vs-robot play.

| Rule id | Article | What is flagged |
|---|---|---|
| CASTLE_ORDER | 3.8.2, 4.4, 4.7.2 | first piece touched in castling is not the king; rook grasped before the king is released; rook released before the king |
| CASTLE_ADJUST | 4.7.2 | adjust between the king's release and the rook's release |
| UNTOUCHED_CONTACT | 4.2.2, 4.3 | arm contact (or grasp) with a piece that is not the mover, victim, castling rook or promotion piece, also in aborted retry attempts |
| DISPLACED / PIECE_TOPPLED | 4.2.2, 7.4 | an uninvolved piece moved more than 0.5 mm during a ply; a piece ends a ply tilted more than 10 deg |
| TWO_HANDS | 4.1, 7.5.4 | pieces touched by more than one arm, or by the arm whose colour does not have the move |
| NO_PRESS / MULTI_PRESS / PRESS_BEFORE_RELEASE | 6.2.1, 6.2.4 | no press, several presses, press at or before the last release |
| PRESS_WRONG_HAND / PRESS_WRONG_BUTTON | 6.2.3, 6.2.1 | pressed by another arm than the one that moved; opponent's button |
| CLOCK_HOVER | 6.2.3 | TCP within 60 mm above the clock footprint (+15 mm) for 0.5 s or more without a press (violation); resting more than 1.5 s over the clock after a press (warning) |
| ADJUST_NO_ANNOUNCE / ADJUST_NOT_OWN_TURN / ADJUST_AFTER_PRESS | 4.2.1, 6.2.5 | adjust without a preceding j'adoube, by the other arm, after the clock press |
| CAPTURE_ORDER | 3.1.1, 4.7.1 | captured piece removed after the capturing piece was released; captured piece not placed off the board |
| PROMO_WRONG_PIECE / PIECE_TOPPLED | 3.7.3.3, 7.5.2 | the piece on the promotion square is not the promotion piece of the PGN; it is not upright (an upside-down rook is not a queen) |
| DISPLACED_UNANNOUNCED | 7.4.1-7.4.2 | a `displaced` event with neither announcement nor restore |
| ILLEGAL_MOVE_ACT / GESTURE_TOUCH | 7.5.1, 4.2.2 | after an `illegal_move` event and before `correction_accepted` the robot grasps/releases/presses/adjusts, or any arm contacts a piece or the clock; the `gesture_start`..`gesture_end` head shake contacts anything |
| TELEPORT | 4.2.2, 7.4 (#88) | a piece moves > 1 mm or turns > 2 deg between consecutive frames with no arm contact in the last 0.5 s (or chain through a touched neighbour); an arm's joints jump > 0.5 rad per frame (real motion <= 0.18); several pieces jumping together = simulator state restore; a piece that was already moving in the 3 frames before (sliding out of the jaws after release, rolling after a knock) or that a touched piece pushed within the window is physics; also each retried move in a log without `state_restores: 0` |
| CLOCK_TOUCH (`clock_events` in the trace, `clock` in the game log) | 6.2.3 | a button-contact episode of the working clock (`clock.py`) that never registered a press (warning); with the same record: k-th switch by the wrong side = PRESS_WRONG_BUTTON, a second press of the same button for one move = MULTI_PRESS, a move without a switch = NO_PRESS |
| (paused_7.4) | 7.4.1-7.4.2 | `Player.play_with_retries` ends a move with phase `paused_7.4` when it displaced/toppled a piece it cannot restore itself: the log must carry an `announce` event (else DISPLACED_UNANNOUNCED); no press is expected |
| MOVE_INCOMPLETE | 3.1.1, 3.8.2 | the physical result does not match the move |

Limits of the arbiter: contact detection is exact in MuJoCo (not a camera), the trace is sampled at 12.5 Hz (a sub-80 ms touch can be missed between frames), "clearly
accidental" cannot be decided so all contact counts, and the real robot needs its own events/vision (the sim arbiter is the specification of what to check).

## Status (updated with each arbiter run; PASS means shown by the arbiter on a trace, CODE means by reading the code only)
| # | Article | Robot behaviour (code location) | Arbiter check | Status |
|---|---|---|---|---|
| 1 | 3.8.2, 4.4, 4.7.2 castling: king first, rook over the king, rook released last | `Player.play`, `kind == "castle"`: king `_relocate`, then rook `_relocate_low`, no adjust in between (commit 9f090631; before it the code moved the ROOK first = violation) | CASTLE_ORDER, CASTLE_ADJUST | **CODE pass, no trace yet**: short-arm castle probe queued (dibs 899); long arm O-O at AlphaZero ply 17 still fails after the king move (rook approach collides with the 116 mm king); eval logs cannot show the order (10 castle rows, warning) |
| 2 | 4.1 one hand | exactly one arm acts per ply (`Player.rk`/`self.mo`); the other stays parked | TWO_HANDS | **PASS** AlphaZero 8-ply trace |
| 3 | 4.2.1 adjust only with announcement, on own move | `maybe_adjust` emits `announce` then `adjust` (j'adoube) before grasping; only the piece just moved, only inside the own ply, before the press | ADJUST_NO_ANNOUNCE / NOT_OWN_TURN / AFTER_PRESS | **CODE pass**; no trace has an adjust with events yet; the 34 adjusts in the old eval logs had no announcement (old code) |
| 4 | 4.2.2, 4.3 touch only what you move | planner clears neighbours by `MIN_CLEAR` 0.6 mm; the wrist camera only looks | UNTOUCHED_CONTACT, DISPLACED, PIECE_TOPPLED (+ aborted attempts) | **PASS** AlphaZero 8 plies (no contact with any other piece, no piece displaced > 0.5 mm); retries and captures/castles not yet traced |
| 5 | 4.3.2/4.3.3 capture: opponent piece first, own piece second | `_to_graveyard(victim)` first, then the mover | CAPTURE_ORDER | **CODE pass**; first traced capture pending (castle probe has Nxe5) |
| 6 | 3.7.3.1/2 en passant | victim removed from ITS square, then the pawn moves (`kind == "en_passant"`) | CAPTURE_ORDER, MOVE_INCOMPLETE | **CODE pass, never traced** |
| 7 | 3.7.3.3, 4.4.4, 4.6 promotion | pawn to the graveyard, then a piece onto the square. User decision (gap 5): a spare queen per colour off to the side of the board; under-promotion reuses a captured piece of that type from the robot's own tray, otherwise the robot pauses with a `needs_piece` event (under-promotion no longer plays a queen: `Fail`). Never an upside-down rook | PROMO_WRONG_PIECE (type = PGN), PIECE_TOPPLED (upright) | **PARTIAL**: type check exists and is tested on synthetic logs; the IK agent is implementing the side spare queen and tray reuse; no promotion trace yet |
| 8 | 4.7 move completed by release; press after the final release | `press_clock` only after the last `release`; the press pulls the retreat into the parking move | NO_PRESS, PRESS_BEFORE_RELEASE, MULTI_PRESS | **PASS** AlphaZero trace (8/8) and eval logs (617/617 timelines) |
| 9 | 6.2.3 same hand | `self.mo` (the mover's arm) presses its own colour's button | PRESS_WRONG_HAND, PRESS_WRONG_BUTTON | **PASS** AlphaZero trace |
| 10 | 6.2.3 no hovering | arm retreats to `ready` then the parking pose; parking TCP is ~370 mm from the clock | CLOCK_HOVER | **PASS** AlphaZero trace (0 s over the clock outside presses); the parking pose is being changed by the rest-pose agent: re-run |
| 11 | 7.4, 7.6 displaced pieces | User decision (gap 3): recovery of knocked-over pieces is a separate planned subproject (skeleton by main). For now: detect, log (`displaced` event) and pause | DISPLACED (0.5 mm), PIECE_TOPPLED, DISPLACED_UNANNOUNCED | **GAP (by decision)**: detect/log/pause only; no restore |
| 12 | 7.5 opponent's illegal move | User decision (gap 4): the robot detects it, shakes its head (pan/wrist oscillation), emits an `illegal_move` event (text for a future TTS) and waits for the correction. `ik_chess/referee.py`: `submit(occupancy)` and `submit_probs(P13)` (the `src/pieces/rules` reader: legal-move log-likelihood and the unexplained-change gap flag, tau 71.7 = 95 % quantile on true train moves); 7.5.1-7.5.5 incl. the second illegal move = loss. Not moving until corrected is the robot's `robot_may_move` gate | ILLEGAL_MOVE_ACT, GESTURE_TOUCH; `test_referee.py` (14 tests) | **PARTIAL**: detection logic and tests pass on scripted moves; the arm gesture and the human-vs-robot loop are the IK agent's; no sim trace with a scripted illegal move yet |
| 13 | 4.2.2, 7.4 retries must continue from the real post-failure state (#88) | `Player.play_with_retries` (IK agent, #88 fix) no longer restores simulator state: drop, home, settle, look, announce/restore displaced pieces (7.4), pause on toppled ones (`paused_7.4`), retry from the true state | TELEPORT (trace frames, aborted attempts, log rows) | **PASS** `scripts/scripted_failure.py` (grasp then forced failure, 1 retry): TELEPORT 0, 0 violations; az95c and az_full3 logs have `state_restores: 0`. (Before the fix: TELEPORT in 68 moves of 22 eval logs.) |

## Remaining gaps
1. Castling is only verified in code; a trace with O-O/O-O-O for both colours and both arms is needed (the long arm near its base is the hard case).
2. Promotion: side spare queen per colour, tray reuse for N/R/B, `needs_piece` pause; upside-down rooks are not allowed.
3. Art. 7.4 recovery is a separate planned subproject (detect/log/pause only until then); the 7.5 head shake and the human-vs-robot loop need the IK agent's gesture and a scripted-illegal-move sim trace; the real perception threshold (tau) is calibrated on real photos, not on the sim.
4. The real arm: the arbiter reads the simulator's contacts; the real robot needs vision-based equivalents (touch events, press detection) and the announcement must be spoken/shown (`j'adoube`).
5. Opera Game and e7-e5 traces do not exist yet; the AlphaZero trace has only 8 plies (no capture, castle, en passant, promotion).


## Appendix: the Articles, verbatim
Edition: FIDE Laws of Chess taking effect from 1 January 2023, handbook.fide.com/chapter/E012023.

> **3.1** It is not permitted to move a piece to a square occupied by a piece of the same colour.
>
> **3.1.1** If a piece moves to a square occupied by an opponent’s piece the latter is captured and removed from the chessboard as part of the same move.
>
> **3.7** The pawn:
>
> **3.7.3** the pawn may move to a square occupied by an opponent’s piece diagonally in front of it on an adjacent file, capturing that piece.
>
> **3.7.3.1** A pawn occupying a square on the same rank as and on an adjacent file to an opponent’s pawn which has just advanced two squares in one move from its original square may capture this opponent’s pawn as though the latter had been moved only one square.
>
> **3.7.3.2** This capture is only legal on the move following this advance and is called an ‘en passant’ capture.
>
> **3.7.3.3** When a player, having the move, plays a pawn to the rank furthest from its starting position, he/she must exchange that pawn as part of the same move for a new queen, rook, bishop or knight of the same colour on the intended square of arrival. This is called the square of ‘promotion’.
>
> **3.7.3.4** The player's choice is not restricted to pieces that have been captured previously.
>
> **3.7.3.5** This exchange of a pawn for another piece is called promotion, and the effect of the new piece is immediate.
>
> **3.8.2** by ‘castling’. This is a move of the king and either rook of the same colour along the player’s first rank, counting as a single move of the king and executed as follows: the king is transferred from its original square two squares towards the rook on its original square, then that rook is transferred to the square the king has just crossed.
>
> **3.8.2.1** The right to castle has been lost:
>
> **3.8.2.2** Castling is prevented temporarily:
>
> **4.1** Each move must be played with one hand only.
>
> **4.2** Adjusting the pieces or other physical contact with a piece:
>
> **4.2.1** Only the player having the move may adjust one or more pieces on their squares, provided that he/she first expresses his/her intention (for example by saying “j’adoube” or “I adjust”).
>
> **4.2.2** Any other physical contact with a piece, except for clearly accidental contact, shall be considered to be intent.
>
> **4.3** Except as provided in Article 4.2.1, if the player having the move touches on the chessboard, with the intention of moving or capturing:
>
> **4.3.1** one or more of his/her own pieces, he/she must move the first piece touched that can be moved.
>
> **4.3.2** one or more of his/her opponent’s pieces, he/she must capture the first piece touched that can be captured.
>
> **4.3.3** one or more pieces of each colour, he/she must capture the first touched opponent’s piece with his/her first touched piece or, if this is illegal, move or capture the first piece touched that can be moved or captured. If it is unclear whether the player’s own piece or his/her opponent’s piece was touched first, the player’s own piece shall be considered to have been touched before his/her opponent’s.
>
> **4.4** If a player having the move:
>
> **4.4.1** touches his/her king and a rook he/she must castle on that side if it is legal to do so
>
> **4.4.2** deliberately touches a rook and then his/her king he/she is not allowed to castle on that side on that move and the situation shall be governed by Article 4.3.1.
>
> **4.4.3** intending to castle, touches the king and then a rook, but castling with this rook is illegal, the player must make another legal move with his/her king (which may include castling with the other rook). If the king has no legal move, the player is free to make any legal move.
>
> **4.4.4** promotes a pawn, the choice of the piece is finalised when the piece has touched the square of promotion.
>
> **4.5** If none of the pieces touched in accordance with Article 4.3 or Article 4.4 can be moved or captured, the player may make any legal move.
>
> **4.6** The act of promotion may be performed in various ways:
>
> **4.6.1** the pawn does not have to be placed on the square of arrival.
>
> **4.6.2** removing the pawn and putting the new piece on the square of promotion may occur in any order.
>
> **4.6.3** If an opponent’s piece stands on the square of promotion, it must be captured.
>
> **4.7** When, as a legal move or part of a legal move, a piece has been released on a square, it cannot be moved to another square on this move. The move is considered to have been made in the case of:
>
> **4.7.1** A capture, when the captured piece has been removed from the chessboard and the player, having placed his/her own piece on its new square, has released this capturing piece from his/her hand.
>
> **4.7.2** Castling, when the player's hand has released the rook on the square previously crossed by the king. When the player has released the king from his/her hand, the move is not yet made, but the player no longer has the right to make any move other than castling on that side, if this is legal. If castling on this side is illegal, the player must make another legal move with his/her king (which may include castling with the other rook). If the king has no legal move, the player is free to make any legal move.
>
> **4.7.3** Promotion, when the player's hand has released the new piece on the square of promotion and the pawn has been removed from the board.
>
> **4.8** A player forfeits his/her right to claim against his/her opponent’s violation of Articles 4.1 – 4.7 once the player touches a piece with the intention of moving or capturing it.
>
> **6.2** Handling the chessclock:
>
> **6.2.1** During the game each player, having made his/her move on the chessboard, shall pause his/her own clock and start his/her opponent’s clock (that is to say, he/she shall press his/her clock). This ‘completes’ the move. A move is also completed if:
>
> **6.2.1.1** the move ends the game (see Articles 5.1.1, 5.2.1, 5.2.2, 9.2.1, 9.6.1 and 9.6.2), or
>
> **6.2.1.2** the player has made his/her next move, when his/her previous move was not completed.
>
> **6.2.2** A player must be allowed to pause his/her clock after making his/her move, even after the opponent has made his/her next move. The time between making the move on the chessboard and pressing the clock is regarded as part of the time allotted to the player.
>
> **6.2.3** A player must press his/her clock with the same hand with which he/she made his/her move. It is forbidden for a player to keep his/her finger on the clock or to ‘hover’ over it.
>
> **6.2.4** The players must handle the chessclock properly. It is forbidden to press it forcibly, to pick it up, to press the clock before moving or to knock it over. Improper clock handling shall be penalised in accordance with Article 12.9.
>
> **6.2.5** Only the player whose clock is running is allowed to adjust the pieces.
>
> **7.3** If a game has started with colours reversed then, if less than 10 moves have been made by both players, it shall be discontinued and a new game played with the correct colours. After 10 moves or more, the game shall continue.
>
> **7.4** Dispaced pieces:
>
> **7.4.1** If a player displaces one or more pieces, he/she shall re-establish the correct position in his/her own time.
>
> **7.4.2** If necessary, either the player or his/her opponent shall pause the chessclock and ask for the arbiter’s assistance.
>
> **7.4.3** The arbiter may penalise the player who displaces the pieces.
>
> **7.5** Illegal moves:
>
> **7.5.1** An illegal move is completed once the player has pressed his/her clock. If during a game it is found that an illegal move has been completed, the position immediately before the irregularity shall be reinstated. If the position immediately before the irregularity cannot be determined, the game shall continue from the last identifiable position prior to the irregularity. Articles 4.3 and 4.7 apply to the move replacing the illegal move. The game shall then continue from this reinstated position.
>
> **7.5.2** If the player has moved a pawn to the furthest distant rank, pressed the clock, but not replaced the pawn with a new piece, the move is illegal. The pawn shall be replaced by a queen of the same colour as the pawn.
>
> **7.5.3** If the player presses the clock without making a move, it shall be considered and penalised as if an illegal move.
>
> **7.5.4** If a player uses two hands to make a single move (for example in case of castling, capturing or promotion) and pressed the clock, it shall be considered and penalised as if an illegal move.
>
> **7.5.5** After the action taken under Article 7.5.1, 7.5.2, 7.5.3 or 7.5.4 for the first completed illegal move by a player, the arbiter shall give two minutes extra time to his/her opponent; for the second completed illegal move by the same player the arbiter shall declare the game lost by this player. However, the game is drawn if the position is such that the opponent cannot checkmate the player’s king by any possible series of legal moves.
>
> **7.6** If, during a game it is found that any piece has been displaced from its correct square, the position before the irregularity shall be reinstated. If the position immediately before the irregularity cannot be determined, the game shall continue from the last identifiable position prior to the irregularity. The game shall then continue from this reinstated position.
>