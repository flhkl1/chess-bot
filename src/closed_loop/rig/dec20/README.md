# Dec 19-20 rig launch files

These are the launchers the Dec 19-20 closed-loop games ran with, kept as dated copies (the live copies sit in the rig laptop's
scratch folder). Paths inside them point at that laptop (`~/.cache/claude-scratch/main/rig`, `~/Desktop/chess/...`), so they are a
record of what ran, not files to run from a fresh checkout.

| file | what it is |
| --- | --- |
| `play_white.sh` | one command for a game with the arm as White: servo preflight, board check, helpers, the game |
| `run_game_white.sh` | starts `play_loop.py` for that game (Stockfish 1500 as White through the arm) |
| `tray_slots_B_1219.json` | table slots fitted to the capture box beside the a-file in the new room (`CL_TRAY_SLOTS`) |
| `pieces_kinglow_knight6.json` | piece table rows: king grasped lower, knight jaw close -6 (`--pieces`) |
| `ik_real_long.game.g32.topp3.homeR.json` | the arm config with the right-side rest pose (`CL_CFG`) |
| `board_state.py` | the board-state reader as it ran: CLAHE fallback and `CL_SIDE_WEIGHT` (the overhead and side weighting) |

`board_state.py` is copied here and not merged into a module because main has no `board_state` module under `src/`, only an older
archived snapshot in `night_1208/run_logs/board_state/`.

Launch:

    PIECES=... play_white.sh NAME FEN

## Capture box spots (added 2026-12-20)

- `tray_slots_B_1219.json`: the 4 box spots the Dec 19 games used. It has no `drop` settings, so the arm sets down at the hover's own heading with the full 18 deg release.
- `tray_slots_B_1220_box5.json`: 5 box spots. Each spot has its own jaw heading (`drop.yaw_deg`) and a narrower release (`drop.release_extra_mm`). In the twin they keep 5.1 mm to the walls and 5.8 mm to earlier pieces, with the wrist camera housing included. Needs the drop patch in `run_real.turn_for_drop` and `play_loop.slot_drop`.
- `tray_slots_B_1220.json`: the same 5 plus 2 spots on the desk past the box's far wall. These are only safe once the lamp cord there is moved about 5 cm away from them.

Launch with `CL_TRAY_SLOTS=<file>`. The ledger resets itself when a game starts with all 32 pieces.
