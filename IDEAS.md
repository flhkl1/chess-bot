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

## Other parked ideas
- **Colour calibration from the starting position.** At the start of a game every piece's colour is known. Learning the set's white/black appearance from that first frame should remove most colour-only errors. That's 30% of the errors on Fenit's wooden sets: a red "P" with a small "p" in the overlays.
- **Chess960 start identification.** Read the back ranks once at the start, perhaps with wrist-camera looks (#21) for uncertain squares. Then lock that arrangement in as the known position for move tracking.
