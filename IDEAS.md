# Ideas for later

This is a parking lot for ideas we may build after the main pipeline works. Add a line and a date, and move an idea to an issue when someone starts on it.

## Talking chess partner (LLM commentary while you play)
*Added 2026-11-17.*

An LLM that talks to the human player during the game, out loud or on screen. For example:
- "Good luck!" at the start, and "Good game!" at the end
- "Nice move" or "Hmm, that one drops a knight" after the human's move
- "That was an illegal move, please put the piece back"
- "Check!", "I'll take that pawn" and similar remarks when the robot moves

**Event sources we already have or are building:**
- **Rules layer** (`src/pieces/rules/`, issue #7). It reads the human's move from the overhead camera and flags changes that no legal move explains. Those flags become the "illegal move" lines.
- **Stockfish.** The engine's score before and after a move rates it as good, inaccuracy, mistake or blunder. Captures, checks, castling, promotion and game over come for free from python-chess.
- **The robot's own move**, from the IK player (#28) or π0.5, so it can announce what it's about to do.

**Sketch:**
1. Turn each event into a small JSON record: move in SAN, eval change, legal or not, whose turn it is, game phase.
2. Send it to a fast LLM (e.g. Claude Haiku) with a short persona prompt: friendly, one sentence, no spoilers about the best move unless asked.
3. Play the reply through text-to-speech on the laptop speaker.
4. Rate-limit the comments so it doesn't talk after every move. Set the difficulty and chattiness from the CLI.

## Illegal-move "head shake" and text-to-speech
*Added 2026-11-18.*

When the referee flags an illegal move by the human (FIDE Art. 7.5; `ik_chess/referee.py`, #81), the arm makes a "no" gesture: it lifts to face the human and shakes its head with small pan or wrist-roll oscillations. It touches nothing, then waits for the position to be corrected. This part is being built in #28.

Later, wire a text-to-speech voice to the same events:
- "That's an illegal move" on `illegal_move`;
- "J'adoube" / "I adjust" before the robot adjusts a piece (Art. 4.2);
- "Check" and similar on the moves, or the LLM commentary above.

## Travel planner: stop trying the same arc eight times
*Added 2026-12-10.*

**How travel works now.** To get from one hover position to the next, `Motion.travel` (`ik_chess/ik_chess/motion.py`) tries a fixed list of 24 route shapes, always in the same order. The first route that stays at least 5 mm from everything wins.
1. **8 arcs, varied by height.** Each arc rises, glides across, and comes down vertically at each end. What changes is the height it must clear above the board: 92 mm first, then 80, 105, 120 and 135 mm, then three low hops for short moves near the base (65, 50 and 40 mm). These are the heights for the default set, whose king is 63 mm; they shift with the tallest piece. The actual peak is a bit higher: 6 mm plus 10% of the distance travelled.
2. **4 slanted routes.** Instead of rising straight up, the gripper comes in at a slant, lifting 20, 50, 90 or 140 mm above the higher end.
3. **12 side routes.** The gripper first goes to a point 80 or 120 mm beside the target, either outward from the board's centre or off to one side, at one of two heights. Then it slants down onto the target.

Along every route, the gripper's tilt and jaw direction change evenly from start to finish. If the IK fails along a route, it tries again with the jaws turning the long way round.

**The problem.** Each arc's peak is set by the highest of three things: its start point, its end point and its target height (`bezier_arc`: `base = max(p0.z, p3.z, clear_z)`). The parked gripper sits about 27 cm above the board, which is above every target height. So from the parking pose, all 8 arcs are the same curve, and the planner fails that one curve 8 times.

**Evidence.** e7e5 on the long arm, 57 mm squares, true piece positions, `IK_SPRING=post`, MuJoCo 3.12.0, main at 0e8282b:
- Leaving the parking pose, 22 routes failed IK before the 23rd, a side route, worked. Those failures cost about 940,000 IK evaluations, nearly 90% of the IK work in the whole move.
- Each of the 8 arcs cost exactly 41,440 IK evaluations, which confirms they are identical. Together that is 331,520 evaluations: about a third of the move's 1.05 million, roughly 5 s of the 27.4 s move.
- Carrying the pawn, the very first arc worked, for only 169 IK evaluations.

To reproduce: pass a `log` callback to `Skills` and count `Kin.n_res` between the `travel_to_pick: arc ...: IK fail` lines.

**To do.**
- [ ] Skip target heights below the starting height, or skip any arc identical to one already tried.
- [ ] Check other moves from the parking pose for the same pattern: every move starts there.

**Why not binary search over the heights.** Binary search only works if feasibility is monotonic: if one height works, every height above it must work too. Here it isn't. Too low and the arm hits pieces; too high and it runs out of reach. So the heights that work form a band in the middle, and a failure doesn't tell you whether to go up or down. With only 8 heights it would also save just a few tries, and in a normal move the first arc already works.

## Other parked ideas
- **Colour calibration from the starting position.** At the start of a game every piece's colour is known. Learning the set's white/black appearance from that first frame should remove most colour-only errors. That's 30% of the errors on Fenit's wooden sets: a red "P" with a small "p" in the overlays.
- **Chess960 start identification.** Read the back ranks once at the start, perhaps with wrist-camera looks (#21) for uncertain squares. Then lock that arrangement in as the known position for move tracking.
